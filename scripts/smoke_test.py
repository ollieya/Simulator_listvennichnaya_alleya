#!/usr/bin/env python3
"""Launch an isolated installed scene and check the vehicle and sensor messages."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    # Separate from both the ordinary ROS master and the interactive simulator.
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:11431',
                      GAZEBO_MASTER_URI='http://127.0.0.1:11432',
                      GAZEBO_IP='127.0.0.1', GAZEBO_MODEL_DATABASE_URI='',
                      IGN_PARTITION='listvennichnaya_publication_smoke')
    log_dir = Path.home()/'.local/state/listvennichnaya/smoke'
    log_dir.mkdir(parents=True, exist_ok=True)
    report = dict(passed=False, checks={})
    log = (log_dir/'roslaunch.log').open('w')
    process = subprocess.Popen(['roslaunch', '-p', '11431', 'listvennichnaya_preview',
                                'training.launch', 'gui:=false', 'dashboard:=false',
                                'project:=true', 'quality:=standard'],
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        import rospy
        from gazebo_msgs.srv import GetWorldProperties
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud, Imu, Image
        rospy.init_node('publication_smoke', anonymous=True)
        rospy.wait_for_service('/gazebo/get_world_properties', timeout=180)
        service = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)
        expected = {'listvennichnaya_preview_environment', 'listvennichnaya_project_route', 'shuttle'}
        deadline = time.monotonic()+120
        names = set()
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError('roslaunch exited unexpectedly')
            names = set(service().model_names)
            if expected <= names:
                break
            time.sleep(1)
        assert expected <= names, ('Missing models', sorted(expected-names))
        report['checks']['world_models'] = sorted(names)
        for topic, cls in [('/shuttle/odom', Odometry), ('/shuttle/imu', Imu),
                           ('/shuttle/lidar/points', PointCloud),
                           ('/shuttle/front_camera/image_raw', Image)]:
            message = rospy.wait_for_message(topic, cls, timeout=90)
            if cls is Image:
                assert message.width > 0 and len(message.data) > 0
            if cls is PointCloud:
                assert len(message.points) > 0
            report['checks'][topic] = 'received'
        report['passed'] = True
    except Exception as exc:
        report['error'] = '{}: {}'.format(type(exc).__name__, exc)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=25)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=10)
        log.close()
        (log_dir/'result.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
        print('Logs: '+str(log_dir))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
