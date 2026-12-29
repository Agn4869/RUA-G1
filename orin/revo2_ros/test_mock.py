"""Run only in an isolated, no-device container."""
import os,sys,subprocess,json,time
from pathlib import Path
import rclpy
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from wire import PREFIX
assert os.environ['ROS_DOMAIN_ID']=='83' and not list(Path('/dev').glob('ttyUSB*'))
rclpy.init()
node=rclpy.create_node('rua_test')
client=node.create_client(Trigger,PREFIX+'/get_state')
assert client.wait_for_service(timeout_sec=6)
future=client.call_async(Trigger.Request())
rclpy.spin_until_future_complete(node,future,timeout_sec=4)
snapshot=json.loads(future.result().message)
assert snapshot['mode']=='mock'
seen={}
for s in ('left','right'):
    node.create_subscription(JointState,PREFIX+'/'+s+'/joint_states',lambda m,side=s:seen.update({side:m}),2)
deadline=time.monotonic()+4
while len(seen)<2 and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
assert len(seen)==2 and all(len(m.position)==6 for m in seen.values())
print("PASS snapshot + 12 joints")
p=subprocess.Popen([sys.executable,'-Bu','console.py'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
def send(cmd):
    p.stdin.write(json.dumps(cmd)+'\n')
    p.stdin.flush()
def next_event(key):
    end=time.monotonic()+6
    while time.monotonic()<end:
        line=p.stdout.readline()
        assert line.startswith('RUA '),line
        event=json.loads(line[4:])
        assert event['mode']=='mock'
        if key in event:return event
        assert 'error' not in event,event
    raise AssertionError(key)
try:
    for _ in range(6):frame=next_event('data')
    send(dict(stop_motion=True,side='left'))
    assert next_event('error')['reason']=='user_stop'
    send(dict(stamp=-1,axis=2,value=500,side='left'))
    assert next_event('error')['reason']=='stale_command'
    frame=next_event("data")
    send(dict(clear_lock=True,side="right",stamp=frame["stamp"]))
    assert next_event("cleared")["cleared"]
    print("PASS stop acknowledgement + expired command + unlock reply")
    for side in ('left','right'):
        for axis,value in [(2,300),(-1,0)]:
            f=next_event('data')
            send(dict(stamp=f['stamp'],side=side,axis=axis,value=value))
            done=next_event('done')
            assert done['side']==side and done['frame'][0][2]==value
    frame=next_event("data")
    send(dict(side="right",axis=2,stamp=frame["stamp"],value=80,cycle=True))
    done=next_event("done")
    assert done["frame"][0][2]==0
    print("PASS both hands, single finger + open + index cycle")
finally:
    p.stdin.close()
    p.wait(timeout=4)
    node.destroy_node()
    rclpy.shutdown()
