"""Run the actual Thumb UART ISR and target update with mock UART registers."""
from pathlib import Path
import struct,sys
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6
from build import STOCK, hashlib

def crc(data):
    x=0
    for v in data:
        x ^= v
        for _ in range(8):
            x=(x>>1) ^ (0x8c if x&1 else 0)
    return x

def motor(b):
    u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
    for a,n in [(0,65536),(0x20000000,8192),(0x40012000,4096)]:u.mem_map(a,n)
    u.mem_write(0x2000,b)
    u.reg_write(UC_ARM_REG_SP,0x20000620)
    base=0x20000008
    u.mem_write(base,b'\x03')
    u.mem_write(base+15,b'\x02')
    def send(rpm=0,q=0,tag=0,brake=0,addr=3,bad=False):
        frame=struct.pack('>BBhhBBB',addr,0x64,rpm,q,20,brake,tag)
        for byte in frame+bytes([crc(frame)^bad]):
            u.mem_write(0x40012c1c,b'\x02\0\0\0')
            u.mem_write(0x40012c0c,bytes([byte]))
            u.reg_write(UC_ARM_REG_LR,0x7001)
            u.emu_start(0x2291,0x7000,count=5000)
        u.reg_write(UC_ARM_REG_R4,base)
        u.reg_write(UC_ARM_REG_R5,base+15)
        u.reg_write(UC_ARM_REG_R6,0x200000d4)
        u.emu_start(0x296b,0x29b0,count=100)
        return struct.unpack('<hhh',u.mem_read(base+22,6))
    send.uc=u
    return send

stock,extended=[Path(p).read_bytes() for p in sys.argv[1:]]
assert hashlib.sha256(stock).hexdigest()==STOCK
assert all(i in range(0x360,0x36c) or i in range(0x5d4,0x5d8) or i in range(0x970,0x974) or a==b
           for i,(a,b) in enumerate(zip(stock,extended)))
a,b=motor(stock),motor(extended)
for rpm in [-32768,-1001,-330,-1,0,1,160,330,1001,32767]:
    old,new=a(rpm),b(rpm)
    assert old[0]==new[0]==max(-1000,min(1000,rpm))*32 and old[2]==new[2],(rpm,old,new)
for q in [0,1,-1,16,-16,24,32,33,-33,5120,-5120,5121,-5121,32767,-32768]:
    assert a(q=q,tag=213)[0]==0
    r=b(q=q,tag=213)
    assert r[0]==(q if abs(q)<=5120 else 0),(q,r)
for _ in range(40):r=b(q=16,tag=213)
assert r==(16,16,16),r
for args in [dict(bad=True),dict(addr=2)]:
    assert b(q=32,tag=213,**args)[0]==16
assert b(1,16,213)[0]==0 and b(q=16,tag=213,brake=255)[0]==0
assert b()[0]==0
print('PASS: UART ISR, CRC/ID, stock compatibility, Q5 target and ramp, stop')

if extended[0x5d4:0x5d8]!=stock[0x5d4:0x5d8]:
    u=b.uc
    for tag in [0xd6,0xd5,0]:
        for val in [-5120,-17,-1,0,1,4,16,5120]:
            assert b(q=val,tag=tag)[0]==(val if tag else 0)
            for kind in (1,2):
                u.mem_write(0x20000008+30,struct.pack('<hh',val,7))
                u.mem_write(0x20000102,struct.pack('<H',0x9876))
                u.mem_write(0x40012c14,bytes([1]))
                u.reg_write(UC_ARM_REG_R0,kind)
                u.reg_write(UC_ARM_REG_LR,0x7001)
                u.emu_start(0x2541,0x7000,count=2000)
                data=bytes(u.mem_read(0x2000019e,10))
                assert data[0:2]==bytes([3,2]) and crc(data[:9])==data[9],data.hex()
                q5=tag==0xd6 and kind==1
                assert struct.unpack('>h',data[4:6])[0]==(val if q5 else 7),data.hex()
                if kind==1: assert int.from_bytes(data[6:8],'big')==0x4c3b+32768*q5
    print('PASS: full UART reply Q5, position marker, legacy, query, CRC')

# Test the existing application reset path, without touching real hardware.
for blob in (stock, extended):
    for sequence,expected in [('aa5564c9',0), ('aa5564c8',1)]:
        u=motor(blob).uc
        for byte in bytes.fromhex(sequence):
            u.mem_write(0x40012c1c,b'\x02\0\0\0')
            u.mem_write(0x40012c0c,bytes([byte]))
            u.reg_write(UC_ARM_REG_LR,0x7001)
            u.emu_start(0x2291,0x7000,count=5000)
        assert u.mem_read(0x2000000c,1)[0]==expected
        if expected:
            # Main loop after the periodic service. Mock the two hardware calls.
            u.mem_map(0xe000e000,4096)
            for addr in (0x2d02,0x4e98,0x4c7c):
                u.mem_write(addr,bytes.fromhex('7047'))
            u.emu_start(0x20fb,0x211e,count=100)
            assert u.mem_read(0xe000ed0c,4)==bytes.fromhex('0400fa05')
print('PASS: stock and extended UART reset request through main loop, mock AIRCR')
