"""Build one MCXA133 programming HEX including the PB2 bootloader, app and centred PWM settings."""
import argparse
from pathlib import Path

# First 48 bytes of the upstream AM32 defaults (Src/DroneCAN/DroneCAN.c);
# retained/tune area is filled with 0xff. Override only named settings below.
DEFAULT=bytes.fromhex('01 03 01 01 23 a0 04 00 0a 64 00 32 02 30 35 31 '
                      '20 00 00 00 01 01 01 1a 18 64 37 0e 00 00 05 00 '
                      '80 80 80 32 00 32 00 00 0f 0a 0a 8d 66 06 01 00')

def settings(reverse,current_a):
    if current_a<2 or current_a>16 or current_a%2:
        raise ValueError('AM32 uses even 2 A increments, from 2 through 16 in this study')
    page=bytearray(DEFAULT+bytes([255])*(192-len(DEFAULT)))
    page[3:5]=bytes((2,20))
    page[7]=1                        # lock stick calibration on a fixed PWM installation
    page[17:19]=bytes((int(reverse),1))
    page[26]=21                      # 860 KV in available 40 KV steps; 880 KV lies halfway
    page[27]=14                      # factory to verify actual motor pole count
    page[28]=0                       # no active brake at stop
    page[32:36]=bytes((125,125,126,35))  # 1000, 2000, 1500 us; nonzero neutral band
    page[38]=0                       # reversible aircraft input, no RC-car brake sequence
    page[43:45]=bytes((85,current_a//2))
    page[46]=2                       # SERVO_IN in Inc/common.h
    return page

def read_hex(path):
    memory={};upper=0;end=False
    for line in Path(path).read_text().splitlines():
        if not line.startswith(':') or end: raise ValueError(f'Bad Intel HEX in {path}')
        record=bytes.fromhex(line[1:]); n=record[0];a=int.from_bytes(record[1:3],'big');kind=record[3]
        if len(record)!=n+5 or sum(record)%256: raise ValueError('HEX checksum/length error')
        data=record[4:-1]
        if kind==0:
            for i,v in enumerate(data):
                if upper+a+i in memory: raise ValueError('Overlapping HEX segment')
                memory[upper+a+i]=v
        elif kind==1 and n==0: end=True
        elif kind in (2,4) and n==2: upper=int.from_bytes(data,'big')<<(4 if kind==2 else 16)
        elif kind not in (3,5): raise ValueError('Unsupported HEX record')
    if not end or not memory: raise ValueError('Incomplete HEX image')
    return memory

def record(address,kind,data):
    payload=bytes((len(data),))+address.to_bytes(2,'big')+bytes((kind,))+bytes(data)
    return ':'+(payload+bytes([-sum(payload)&255])).hex().upper()

def build(boot,app,profile):
    b=read_hex(boot);a=read_hex(app)
    if min(b)!=0 or max(b)>=0x4000 or min(a)!=0x4000 or max(a)>=0xe000:
        raise ValueError('Expected MCXA133 sectors boot 0x0000, app 0x4000, settings 0xe000')
    for image,origin,limit in ((b,0,0x4000),(a,0x4000,0xe000)):
        vec=bytes(image[origin+i] for i in range(8))
        stack=int.from_bytes(vec[:4],'little'); handler=int.from_bytes(vec[4:],'little')
        if not 0x20000000<=stack<=0x20006000 or not handler&1 or not origin<=handler<limit:
            raise ValueError('Invalid MCXA SRAM/Thumb vector')
    memory={**b,**a,**dict(enumerate(profile,0xe000))}
    keys=sorted(memory);lines=[];i=0
    while i<len(keys):
        start=keys[i];chunk=[]
        while i<len(keys) and keys[i]==start+len(chunk) and len(chunk)<16:
            chunk.append(memory[keys[i]]);i+=1
        lines.append(record(start,0,chunk))
    lines.append(record(0,1,[]))
    return '\n'.join(lines)+'\n'

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    for n in ('boot','app','output'): cli.add_argument(n,type=Path)
    cli.add_argument('--reverse',action='store_true',help='Reverse the calibrated phase ordering')
    cli.add_argument('--current-a',type=int,default=8,help='Provisional per-stage limiter, verify on load')
    a=cli.parse_args()
    try:
        text=build(a.boot,a.app,settings(a.reverse,a.current_a))
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(text)
    except (ValueError,OSError) as err: cli.error(str(err))

if __name__=='__main__':
    main()
