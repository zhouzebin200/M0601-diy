"""Compile the Q5 extension for exactly one stock revision. Does no device I/O."""
import hashlib
from pathlib import Path
import subprocess
import sys
import tempfile

STOCK = '48875a2ed5e0122ef12ef0599a2e4305fd8a5b8167bdad4d09174053ac65714f'
HERE = Path(__file__).resolve().parent

def build(src, dst, feedback=False):
    b = bytearray(src.read_bytes())
    if hashlib.sha256(b).hexdigest() != STOCK:
        raise ValueError('Requires M0601C-111 stock 3433220615N')
    if src.resolve() == dst.resolve() or (dst.exists() and src.samefile(dst)):
        raise ValueError('Keep stock image separate')
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        (d/'entry.S').write_text("""
.syntax unified
.cpu cortex-m0
.thumb
.section .decode,"ax"
mov r0,r6
bl velocity_q5
strh r0,[r5,#24]
b 0x237a
nop
.section .target,"ax"
ldrh r0,[r4,#24]
b 0x2980
""")
        (d/'map.ld').write_text("""
SECTIONS {
 .decode 0x2360 : { *(.decode) }
 .feedback 0x25d4 : { *(.feedback) }
 .target 0x2970 : { *(.target) }
 .text 0x624c : { *(.text*) *(.rodata*) }
 /DISCARD/ : { *(.comment*) *(.ARM.exidx*) }
}
""")
        subprocess.run(['arm-none-eabi-gcc','-mcpu=cortex-m0','-mthumb','-Os','-ffreestanding',
                        '-nostdlib','-Tmap.ld','entry.S',*(['-DFEEDBACK_Q5',str(HERE/'feedback.S')] if feedback else []),str(HERE/'velocity.c'),'-o','q5.elf'],
                       check=True,cwd=d)
        for section,offset,length in [('decode',0x360,12),('target',0x970,4),('text',0x424c,None)]+([('feedback',0x5d4,4)] if feedback else []):
            subprocess.run(['arm-none-eabi-objcopy','-O','binary','-j','.'+section,'q5.elf',section],
                           check=True,cwd=d)
            data=(d/section).read_bytes()
            if not data or (length and len(data)!=length) or offset>len(b):
                raise ValueError('Unexpected section layout')
            b[offset:offset+len(data)]=data
    b.extend(bytes(-len(b)%4))
    if not 16972<len(b)<18432:
        raise ValueError('Extension does not fit final block')
    dst.write_bytes(b)
    print(len(b),hashlib.sha256(b).hexdigest())

if __name__=='__main__':
    build(Path(sys.argv[1]),Path(sys.argv[2]), '--feedback' in sys.argv)
