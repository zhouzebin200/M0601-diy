"""Single ID 1 on an isolated, unloaded USB-RS485 bench. Explicit opt-in only."""
import os,sys,termios,tty,fcntl,time,select,struct,signal,statistics,csv,math
from pathlib import Path
from collections import deque
clock=time.monotonic
CPR=32768
K=CPR/60
def crc(b):
 x=0
 for v in b:
  x^=v
  for _ in range(8):x=(x>>1)^(140 if x&1 else 0)
 return x
def packet(v,tag=214):
 if not math.isfinite(v) or abs(v)>60:raise ValueError(v)
 p=struct.pack('>BBhhBBB',1,100,0,round(v*32),20,0,tag)
 return p+bytes([crc(p)])
def check(c,msg):
 if not c: raise RuntimeError(msg)
def send(p):
 check(os.write(fd,p)==10,'short TX')
def read(p):
 if select.select([fd],[],[],0)[0]:raise IOError('stale RX '+os.read(fd,128).hex())
 send(p);end=clock()+.03;b=b''
 while len(b)<10 and select.select([fd],[],[],max(0,end-clock()))[0]:
  v=os.read(fd,128)
  if not v:break
  b+=v
 check(len(b)==10 and crc(b[:9])==b[-1] and b[:2]==bytes([1,2]) and b[8]==0,'bad feedback '+b.hex())
 c,v,p=struct.unpack('>hhH',b[2:8])
 check(abs(c)<4096,'current '+str(c))
 return c,v,p
def status():
 c,v,p=read(bytes.fromhex('01740000000000000004'))
 print('Status',p>>8,'C',v,'rpm',flush=True)
 check(v==0 and 1<=p>>8<45,'status')
 time.sleep(.025)
def phase(name,sec,request,limit,goal=0):
 global pos,last
 start=clock();prev=start;d=[]
 while clock()-start<sec:
  t=clock()
  check(t-prev<.045,'host stall');prev=t
  cmd=round(request(t-start,d)*32)/32
  check(abs(cmd)<=limit,'limit')
  c,f,p=read(packet(cmd));now=clock()
  check(p&32768,'missing Q5 marker '+str((c,f,p)))
  p&=32767;fb=f/32
  check(abs(fb)<limit*1.22+3,'overspeed '+str(fb))
  delta=0 if last is None else (last-p+16384)%32768-16384
  check(abs(delta)<max(60,(limit+4)*K*.036),'encoder step')
  pos+=delta;last=p
  d.append((now-start,pos,fb,c))
  rows.append([name,goal,now,now-start,cmd,fb,p,pos,c])
  if len(d)>=3 and d[-1][0]-d[0][0]>.12:
   i=next(r for r in reversed(d) if d[-1][0]-r[0]>=.1)
   speed=(pos-i[1])/K/(d[-1][0]-i[0])
   check(abs(speed)<limit*1.2+1.5,'encoder overspeed')
   if name in ('steady','trim'):check(speed*math.copysign(1,goal)>-.45,'direction')
  time.sleep(max(0,t+.01-clock()))
 check(len(d)>=3,'no samples')
 return d
def stop(limit):
 for j in range(6):
  d=phase('stop',1.25 if not j else .55,lambda t,d:0,limit)
  end=[x for x in d if x[0]>=d[-1][0]-.45]
  span=max(x[1] for x in end)-min(x[1] for x in end)
  if span<=15 and abs(d[-1][2])<.4:break
 print('stop span',span,'fb',d[-1][2],flush=True)
 check(span<=15 and abs(d[-1][2])<.4,'settling')
 status()
def sweep(v,trim=False):
 limit=abs(v)
 ramp=max(.15,limit/20)
 phase('up',ramp,lambda t,d:v*t/ramp,limit,v)
 def control(t,d):
  if not trim or not d:return v
  err=(d[-1][0]-d[0][0])*v-(d[-1][1]-d[0][1])/K
  return v+max(-.125,min(.125,err*3))
 d=phase('trim' if trim else 'steady',8 if limit<=.5 else 4,control,limit+(.125 if trim else 0),v)
 phase('down',ramp,lambda t,d:v*(1-t/ramp),limit,v)
 stop(limit)
 sub=[x for x in d if x[0]>=1]
 avg=(sub[-1][1]-sub[0][1])/K/(sub[-1][0]-sub[0][0])
 print('goal',v,'encoder',round(avg,4),'q5',round(statistics.mean(x[2] for x in sub),4),'fb range',min(x[2] for x in sub),max(x[2] for x in sub),flush=True)
 check(abs(avg-v)<.20*limit+.05,'tracking')
def run(task):
 global fd,pos,last,rows
 rows=[];last=None;pos=0
 fd=os.open('/dev/cu.usbserial-0001',os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
 old=termios.tcgetattr(fd);armed=False
 try:
  fcntl.ioctl(fd,termios.TIOCEXCL);tty.setraw(fd,termios.TCSANOW)
  a=termios.tcgetattr(fd);a[4]=a[5]=termios.B115200;a[2]=termios.CLOCAL|termios.CREAD|termios.CS8
  termios.tcsetattr(fd,termios.TCSANOW,a)
  time.sleep(.12);status();armed=True
  stop(0);task()
 finally:
  if armed:
   for _ in range(7):
    try:
     send(packet(0,0));time.sleep(.015)
     if select.select([fd],[],[],0)[0]:os.read(fd,128)
    except OSError as e:print('stop failed',e);break
  termios.tcsetattr(fd,termios.TCSANOW,old);os.close(fd)
  out=Path('artifacts/M0601C_V2')/time.strftime('%H%M%S.csv')
  with out.open('w') as f:
   w=csv.writer(f);w.writerow('phase goal monotonic elapsed cmd feedback_rpm pos count current_raw'.split());w.writerows(rows)
  print(out)
if __name__=='__main__':
 signal.signal(signal.SIGTERM,lambda *_:sys.exit(2))
 check(sys.argv[1] in ('--sweep','--trim'),'select test')
 def test():
  for s in sys.argv[2:]:
   v=float(s);check(.25<=abs(v)<=60,'range')
   sweep(v,sys.argv[1]=='--trim')
 run(test)
