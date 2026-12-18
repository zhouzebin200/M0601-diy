from pathlib import Path
import csv, math, statistics as st, itertools, sys
root=Path('artifacts/M0601C_V2')
speed=[]
points=[]
mm=math.pi*82/32768
for file in sorted(root.glob('[0-9]'*6+'.csv')):
    with file.open() as f:
        target=None
        for (phase,g),group in itertools.groupby(csv.DictReader(f),lambda r:(r['phase'],float(r['goal']))):
            data=[(float(r['elapsed']),int(r['count']),float(r['feedback_rpm'])) for r in group]
            if phase=='move': target=g
            if phase=='stop' and target is not None:
                points.append([file.stem,len(points)+1,int(target),data[-1][1],round((data[-1][1]-target)*mm,4)])
                target=None
            if phase not in ('steady','trim'): continue
            start=1 if abs(g)<=.5 else 2
            d=[r for r in data if r[0]>=start]
            if len(d)<10:continue
            def rpm(x,y):return (y[1]-x[1])*60/32768/(y[0]-x[0])
            marks=[min(data,key=lambda r:abs(r[0]-t/2)) for t in range(start*2,round(d[-1][0]*2)+1)]
            wins=[rpm(a,b) for a,b in zip(marks,marks[1:])]
            avg=rpm(d[0],d[-1])
            speed.append([file.stem,phase,g,*[round(x,5) for x in (avg,st.mean(r[2] for r in d),st.pstdev(wins),min(wins),max(wins),100*(avg/g-1))]])
if __name__=='__main__':
    for r in speed+points: print(*r)

def table(name,headers,rows):
    with (root/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(headers)
        w.writerows(rows)
    return '<table><tr>'+''.join(f'<th>{h}</th>' for h in headers)+'</tr>'+''.join(
        '<tr>'+''.join(f'<td>{x}</td>' for x in row)+'</tr>' for row in rows)+'</table>'

if __name__=='__main__':
    page="""<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
    <title>M0601C-111 单轮测试</title><style>
    body{max-width:1020px;margin:5% auto;padding:0 18px;color:#162b42;font:16px/1.65 system-ui}
    h2{margin-top:2em;border-top:2px solid #08796d;padding-top:12px}table{border-collapse:collapse;font:14px/2 monospace;width:100%;display:block;overflow:auto}
    td,th{text-align:right;padding:3px 10px;white-space:nowrap}th{background:#153854;color:white}
    tr:nth-child(odd){background:#edf5f5}strong{color:#08796d}aside{background:#fff5df;padding:16px}
    </style><strong>2026-12-16　/　USB–RS485　/　ID 1　/　V2 fd73c448</strong>
    <h1>M0601C-111 单轮台架记录</h1>
    <aside>架空、空载。编码器按 32768 计数/圈，轮周距离按直径 82 mm 折算。所有读数来自同一电机，无外部位移基准。无法据此证明整车亚厘米定位。</aside>
    <h2>低速波动</h2><p>各列为编码器每 0.5 秒平均转速的总体标准差，越小越平稳。固定指令与两轮补偿试验的起始角度可能不同。补偿在电脑端按累计角度误差修正速度，比例增益 3/s，修正量限幅 ±0.125 rpm。电机内没有这层补偿。</p>"""
    low=[]
    for v in (.25,-.25,.5,-.5,1,-1,2,-2):
        base=[r[5] for r in speed if r[2]==v and r[1]=='steady']
        trim=[r[5] for r in speed if r[2]==v and r[1]=='trim']
        low.append([v,' / '.join(map(str,base)),*trim,*['—']*(2-len(trim))])
    page+=table('ripple',['目标 rpm','固定指令','补偿首次','补偿复测'],low)
    page+='<h2>固定端点往返</h2><p>目标相隔 636 计数，约 5 mm。接近速度上限 1 rpm，剩余 12 计数内发零速，停稳后取末次位置。每个端点只从一个方向接近。正误差表示偏向正转方向。</p>'
    for target in sorted(set(p[2] for p in points)):
        e=[p[4] for p in points if p[2]==target]
        page+=f'<p><strong>目标 {target} 计数</strong>　平均偏差 {st.mean(e):+.4f} mm　标准差 {st.pstdev(e):.4f} mm　极差 {max(e)-min(e):.4f} mm</p>'
    page+=table('endpoints',['文件','序号','目标计数','停稳计数','偏差 mm'],points)
    page+='<h2>全部速度档位</h2><p>steady 为固定指令，trim 为电脑补偿。单位 rpm。0.25 和 0.5 档保持 8 秒，舍去前 1 秒。其余档保持 4 秒，舍去前 2 秒以避开加速尾段。编码器均速按位置差与主机单调时钟计算，反馈列为 D6 小数反馈均值。最小、最大和标准差均按不重叠的 0.5 秒窗口统计。偏差为编码器均速相对目标的百分比。</p>'
    page+=table('speeds',['文件','控制','目标','编码器','反馈','标准差','最小','最大','偏差 %'],speed)
    page+='<p>首次 −2 rpm 停车后检测到回摆，脚本中止。随后保持末段 0.45 秒位置极差 ≤15 计数、末次反馈绝对值 &lt;0.4 rpm 的条件，将允许停稳时间从 1.25 秒延长到最多 4 秒后复测。171514 为停机检查。</p><p>V2 使用 D6 扩展速度帧，速度字段单位 1/32 rpm。0x74 查询仍返回整数。反馈分辨率不等于测量准确度。10–60 rpm 存在系统性偏差，建议用独立转速计复核后再做比例标定。</p>'
    (root/'index.html').write_text(page,encoding='utf-8')
