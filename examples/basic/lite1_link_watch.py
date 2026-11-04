"""Linux 旁路日志采集，手动运行 main() 才启动。输出目录必须新建；接口取自配置。
普通采样约每秒一次，硬件计数/内核查询约每 10 秒一次；它不连接 SDK、不读 AA 温度，
不执行自动停机。电脑采集时间用于与手部 JSONL 对齐。

Passive one-hour capture; never opens the hand SDK or robot connection.
"""
import argparse
import datetime,json,os,subprocess,time
from pathlib import Path
root=Path(__file__).resolve().parents[2]
def now():return datetime.datetime.now().astimezone().isoformat(timespec='milliseconds')
def capture(cmd):
 try:
  r=subprocess.run(cmd,capture_output=True,text=True,timeout=4)
  return {'returncode':r.returncode,'stdout':r.stdout,'stderr':r.stderr}
 except Exception as e:return {'error':str(e)}
def read(p):
 try:return p.read_text().strip()
 except OSError as e:return str(e)

def main():
    parser = argparse.ArgumentParser(description="只读采集 Lite1 网卡链路和日志一小时，不连接 SDK")
    parser.add_argument("output", type=Path, help="新的监控输出目录")
    parser.add_argument("--config", type=Path, default=root/"config/lite1_pick_place.json")
    args = parser.parse_args()
    iface = json.loads(args.config.read_text())["hand_interface"]
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    print(f"只读链路监控已启动：{iface}；日志：{out.resolve()}；Ctrl+C 停止。", flush=True)
    handles=[]; children=[]; end=time.monotonic()+3600
    positions={str(p):(p.stat().st_ino,p.stat().st_size) for p in root.glob('lite1*.log')}
    last=None; next_stats=0; journal_since=time.time(); kernel_seen=set()
    try:
     for name,cmd in [('link_events.log',['ip','-ts','monitor','link','dev',iface])]:
      f=(out/name).open('w');handles.append(f)
      children.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT))
     with (out/'samples.jsonl').open('a',buffering=1) as samples, (out/'test_log.jsonl').open('a',buffering=1) as logs, (out/'alerts.log').open('a',buffering=1) as alerts:
      while time.monotonic()<end:
       base=Path('/sys/class/net')/iface
       row={'time':now(),'carrier':read(base/'carrier'),'operstate':read(base/'operstate')}
       for field in ('rx_packets','tx_packets','rx_errors','tx_errors','rx_dropped','carrier_changes'):
        row[field]=read(base/('statistics/'+field if field!='carrier_changes' else field))
       if row['carrier']!=last:
        alerts.write(f"{row['time']} carrier: {last} -> {row['carrier']}\n");last=row['carrier']
       if time.monotonic()>=next_stats:
        row['ethtool']=capture(['ethtool','-S',iface]);next_stats=time.monotonic()+10
        until=time.time()
        events=capture(['journalctl','-k','--since',datetime.datetime.fromtimestamp(journal_since-2).strftime('%Y-%m-%d %H:%M:%S'),'--until',datetime.datetime.fromtimestamp(until).strftime('%Y-%m-%d %H:%M:%S'),'--no-pager','-q','-o','short-iso-precise'])
        row['kernel_poll_returncode']=events.get('returncode')
        with (out/'kernel.log').open('a') as kernel:
         if events.get('error') or events.get('stderr'):kernel.write(now()+' '+str(events)+'\n')
         for line in events.get('stdout','').splitlines():
          if line not in kernel_seen:
           kernel.write(line+'\n');kernel_seen.add(line)
        journal_since=until
       samples.write(json.dumps(row)+'\n')
       for p in root.glob('lite1*.log'):
        st=p.stat();inode,offset=positions.get(str(p),(st.st_ino,0))
        if inode!=st.st_ino or st.st_size<offset:offset=0
        with p.open('rb') as f:
         f.seek(offset);data=f.read();positions[str(p)]=(st.st_ino,f.tell())
        if data:
         text=data.decode(errors='replace');logs.write(json.dumps({'observed_at':now(),'file':p.name,'text':text},ensure_ascii=False)+'\n')
         if any(w in text for w in ('Hand disconnected','错误','过温','OVERTEMPERATURE')):
          alerts.write(f'{now()} {p.name}: {text}\n')
       tmp=out/'status.tmp';tmp.write_text(json.dumps({'status':'monitoring','pid':os.getpid(),'updated_at':now(),'carrier':row['carrier'],'seconds_remaining':round(end-time.monotonic()),'capture_processes':[{ 'pid':c.pid,'exit_code':c.poll()} for c in children]}));tmp.replace(out/'status.json')
       time.sleep(1)
    finally:
     for c in children:
      if c.poll() is None:
       c.terminate()
       try:c.wait(timeout=3)
       except subprocess.TimeoutExpired:c.kill();c.wait()
     for f in handles:f.close()
     (out/'status.json').write_text(json.dumps({'status':'stopped','pid':os.getpid(),'updated_at':now()}))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("链路监控已停止。")
