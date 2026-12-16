#!/usr/bin/env python3
"""Read-only ROS camera inventory. Never calls motion or calibration-write APIs."""
import argparse
import json
from pathlib import Path
import time


def main():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_msgs.msg import TFMessage
    from rcl_interfaces.srv import ListParameters, GetParameters
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message, get_service
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=6)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=['--ros-args', '--log-level', 'error'])
    node = rclpy.create_node('inex_readonly_camera_inventory')
    result = {'recorded_at_unix': time.time(), 'read_only': True,
              'camera_info': {}, 'image_headers': {}, 'extrinsics': {},
              'tf': {}, 'parameters': {}, 'device_info': {}, 'errors': []}
    subscriptions = []
    def spin_for(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.1)
    def dictionary(msg): return dict(message_to_ordereddict(msg))
    def tf_callback(msg, topic):
        for transform in msg.transforms:
            key = transform.header.frame_id+' -> '+transform.child_frame_id
            result['tf'][key] = {'topic': topic, 'transform': dictionary(transform)}
    for topic in ['/tf', '/tf_static']:
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL) if topic=='/tf_static' else qos_profile_sensor_data
        subscriptions.append(node.create_subscription(TFMessage, topic,
            lambda msg, topic=topic: tf_callback(msg,topic), qos))
    spin_for(2)
    topics = node.get_topic_names_and_types()
    result['topics'] = dict(topics)
    result['services'] = dict(node.get_service_names_and_types())
    result['nodes'] = node.get_node_names_and_namespaces()
    def save(msg, topic, group): result[group][topic] = dictionary(msg)
    for topic, types in topics:
        if types == ['sensor_msgs/msg/CameraInfo']:
            subscriptions.append(node.create_subscription(CameraInfo, topic,
                lambda msg, topic=topic: save(msg,topic,'camera_info'), qos_profile_sensor_data))
        elif types == ['sensor_msgs/msg/Image'] and '/camera/' in topic:
            def image(msg, topic=topic):
                result['image_headers'][topic] = {
                    'header':dictionary(msg.header), 'width':msg.width,
                    'height':msg.height,'encoding':msg.encoding,'step':msg.step}
            subscriptions.append(node.create_subscription(Image, topic, image, qos_profile_sensor_data))
        elif any(t.endswith('/Extrinsics') for t in types):
            try:
                cls = get_message(types[0])
                for qos in [qos_profile_sensor_data, QoSProfile(depth=10,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)]:
                    subscriptions.append(node.create_subscription(cls, topic,
                        lambda msg, topic=topic: save(msg,topic,'extrinsics'), qos))
            except Exception as exc: result['errors'].append(f'{topic}: {exc}')
    spin_for(args.seconds)
    def service(name, cls, request):
        client = node.create_client(cls,name)
        try:
            if not client.wait_for_service(timeout_sec=.5): raise RuntimeError('unavailable')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node,future,timeout_sec=2)
            if not future.done(): raise TimeoutError(name)
            return future.result()
        finally: node.destroy_client(client)
    # Component endpoints can be discoverable before their node announcement.
    # Derive parameter node prefixes from the service graph as well.
    parameter_nodes = {namespace.rstrip('/')+'/'+name for name,namespace in result['nodes']}
    parameter_nodes.update(name[:-len('/list_parameters')] for name in result['services']
                           if name.endswith('/list_parameters'))
    for prefix in sorted(parameter_nodes):
        namespace, name = prefix.rsplit('/',1)
        if 'camera' not in namespace and not any(s in name for s in ('wrist','d405','gemini')): continue
        try:
            names = service(prefix+'/list_parameters',ListParameters,ListParameters.Request()).result.names
            selected = [n for n in names if any(s in n for s in (
                'serial','frame','tf','profile','width','height','distort','align','register',
                'info_url','camera_name','sync','depth_units','color.enable','enable_color','enable_depth'))]
            response = service(prefix+'/get_parameters',GetParameters,GetParameters.Request(names=selected))
            result['parameters'][prefix] = dict(zip(selected,[dictionary(v) for v in response.values]))
        except Exception as exc: result['errors'].append(f'{prefix}: {exc}')
    for name, types in result['services'].items():
        if name.endswith(('/get_device_info','/device_info')) and '/camera' in name:
            try:
                cls = get_service(types[0])
                result['device_info'][name] = dictionary(service(name,cls,cls.Request()))
            except Exception as exc: result['errors'].append(f'{name}: {exc}')
    result['publishers'] = {}
    for topic in result['camera_info']:
        result['publishers'][topic] = [
            {'node_name':p.node_name,'node_namespace':p.node_namespace}
            for p in node.get_publishers_info_by_topic(topic)]
        info = result['camera_info'][topic]
        camera = topic.strip('/').replace('/','__')
        data = {'image_width':info['width'],'image_height':info['height'],
                'camera_name':camera,'distortion_model':info['distortion_model'],
                'camera_matrix':{'rows':3,'cols':3,'data':info['k']},
                'distortion_coefficients':{'rows':1,'cols':len(info['d']),'data':info['d']},
                'rectification_matrix':{'rows':3,'cols':3,'data':info['r']},
                'projection_matrix':{'rows':3,'cols':4,'data':info['p']}}
        (args.out/(camera+'.yaml')).write_text(yaml.safe_dump(data,sort_keys=False))
    (args.out/'inventory.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'camera_info_topics':list(result['camera_info']),
                      'extrinsics_topics':list(result['extrinsics']),
                      'tf_edges':len(result['tf']),'device_info':result['device_info'],
                      'errors':result['errors']},ensure_ascii=False,indent=2))
    node.destroy_node();rclpy.shutdown()


if __name__=='__main__': main()
