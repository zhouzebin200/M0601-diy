"""Bench only. Alternate two fixed encoder targets on one isolated wheel."""
import sys, signal, math
import bench_v2 as b

def task():
    origin=b.pos
    step=round(5*b.CPR/(math.pi*82))
    for i in range(16):
        goal=origin+(step if i%2==0 else 0)
        direction=1 if i%2==0 else -1
        done=False
        def request(t,d):
            nonlocal done
            error=(goal-b.pos)*direction
            b.check(-200<error<step+200,'excursion')
            if error<=12: done=True
            if done:return 0
            return direction*min(1,max(.25,6*(error-10)/b.K),.25+t*6)
        b.phase('move',2.15,request,1,goal)
        b.stop(1)
        print(i+1,'goal',goal,'actual',b.pos,'error mm',(b.pos-goal)*math.pi*82/b.CPR)
        b.check(done and abs(b.pos-goal)<150,'endpoint')

if __name__=='__main__':
    b.check(sys.argv[1:]==['--repeat'],'specify --repeat')
    signal.signal(signal.SIGTERM,lambda *_:sys.exit(2))
    b.run(task)
