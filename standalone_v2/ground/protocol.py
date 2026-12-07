"""Omni8 USB framing and authenticated, one-response-per-beacon wire format."""
import hmac
import json
import os
import secrets
import struct
from pathlib import Path

MASK = (1 << 64) - 1
HEADER = struct.Struct('<2sBBIQII')
BODY = struct.Struct('<BB7h')
FRAME_BYTES = 48
DISARM, ARM, DRIVE, KILL = range(4)

def siphash(key, data):
    """SipHash-2-4, 64-bit little-endian tag for a 128-bit pair key."""
    if len(key) != 16:
        raise ValueError('Pair key must be 16 bytes')
    a, b = struct.unpack('<QQ', key)
    v = [a ^ 0x736f6d6570736575, b ^ 0x646f72616e646f6d,
         a ^ 0x6c7967656e657261, b ^ 0x7465646279746573]
    def rotate(x,n):
        return (x << n | x >> (64-n)) & MASK
    def mix():
        v[0]=(v[0]+v[1])&MASK; v[1]=rotate(v[1],13)^v[0]; v[0]=rotate(v[0],32)
        v[2]=(v[2]+v[3])&MASK; v[3]=rotate(v[3],16)^v[2]
        v[0]=(v[0]+v[3])&MASK; v[3]=rotate(v[3],21)^v[0]
        v[2]=(v[2]+v[1])&MASK; v[1]=rotate(v[1],17)^v[2]; v[2]=rotate(v[2],32)
    cut = len(data) // 8 * 8
    blocks = [n[0] for n in struct.iter_unpack('<Q',data[:cut])]
    blocks.append(int.from_bytes(data[cut:],'little') | ((len(data)&255)<<56))
    for m in blocks:
        v[3] ^= m
        mix(); mix()
        v[0] ^= m
    v[2] ^= 255
    for _ in range(4): mix()
    return struct.pack('<Q',v[0]^v[1]^v[2]^v[3])

def encode(p):
    raw = bytearray([0])
    start = 0
    for v in p:
        if v:
            raw.append(v)
        else:
            raw[start] = len(raw)-start
            start=len(raw); raw.append(0)
    raw[start]=len(raw)-start
    return bytes(raw)+b'\x00'

def decode(p):
    if len(p) != FRAME_BYTES+1 or 0 in p:
        raise ValueError('Invalid USB frame')
    raw=bytearray(); i=0
    while i<len(p):
        end=i+p[i]
        if end>len(p): raise ValueError('Invalid COBS run')
        raw.extend(p[i+1:end]); i=end
        if i<len(p): raw.append(0)
    if len(raw)!=FRAME_BYTES: raise ValueError('Bad decoded length')
    return bytes(raw)

def pair_files(directory):
    """Create private station credentials and the matching MCU build header together."""
    directory=Path(directory)
    directory.mkdir(mode=0o700,parents=True,exist_ok=False)
    key=secrets.token_bytes(16); pair=secrets.randbelow(0xffffffff)+1
    header=('#define OMNI_PAIR_ID 0x%08xu\n' % pair +
            '#define OMNI_PAIR_KEY {'+', '.join('0x%02x'%v for v in key)+'}\n')
    contents={'pair.json':json.dumps({'pair_id':pair,'key':key.hex()},indent=2)+'\n',
              'pair_config.h':header}
    for name, value in contents.items():
        with os.fdopen(os.open(directory/name,os.O_CREAT|os.O_EXCL|os.O_WRONLY,0o600),'w') as out:
            out.write(value)

def read_pair(path):
    info=json.loads(Path(path).read_text())
    key=bytes.fromhex(info['key']); pair=info['pair_id']
    if len(key)!=16 or type(pair) is not int or not 0<pair<=0xffffffff:
        raise ValueError('Invalid pair file')
    return pair,key

def read_beacon(p,pair,key):
    if len(p)!=FRAME_BYTES or not hmac.compare_digest(p[40:],siphash(key,p[:40])):
        raise ValueError('Invalid beacon authentication')
    magic,version,kind,wire_pair,boot,seq,stamp=HEADER.unpack_from(p)
    if (magic,version,kind,wire_pair)!=(b'O2',1,1,pair) or not boot or not seq:
        raise ValueError('Unexpected beacon')
    state,flags,mv,amps,r,pitch,yaw,alt,reserved=struct.unpack_from('<BBH6h',p,24)
    if reserved: raise ValueError('Unknown beacon format')
    return (boot,seq,stamp), (state,flags,mv,amps,r,pitch,yaw,alt)

def make_reply(pair,key,challenge,action,acc=(0,0,0),angles=(0,0,0)):
    if action not in (DISARM,ARM,DRIVE,KILL) or len(acc)!=3 or len(angles)!=3:
        raise ValueError('Invalid request')
    if any(abs(v)>1000 for v in acc) or any(abs(v)>18000 for v in angles):
        raise ValueError('Command exceeds protocol units')
    if action!=DRIVE and any((*acc,*angles)): raise ValueError('Neutral command required')
    p=HEADER.pack(b'O2',1,2,pair,*challenge)+BODY.pack(action,0,*acc,*angles,0)
    return p+siphash(key,p)
