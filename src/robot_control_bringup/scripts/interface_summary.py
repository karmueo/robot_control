#!/usr/bin/env python3
"""联合启动时只读查询设备接口，打印一次后退出。"""

import time

import rclpy
from rclpy.utilities import remove_ros_args


def snapshot(node, devices):
    result = {}
    visible = set(node.get_node_names_and_namespaces())
    for path in devices:
        namespace, _, name = path.rpartition("/")
        key = (name, namespace or "/")
        if key not in visible:
            continue
        try:
            topics = node.get_publisher_names_and_types_by_node(*key)
            services = node.get_service_names_and_types_by_node(*key)
        except RuntimeError:
            # 两次查询之间节点可能退出，下一轮重新发现。
            continue
        result[path] = (
            sorted((topic, types) for topic, types in topics
                   if topic not in ("/rosout", "/parameter_events")),
            sorted((service, types) for service, types in services
                   if not any(t.startswith("rcl_interfaces/srv/") for t in types)),
        )
    return result


def format_summary(devices, interfaces):
    lines = ["========== ROS 2 设备接口 =========="]
    for path in devices:
        lines.append(f"[{path}]")
        if path not in interfaces:
            lines.append("  未发现节点")
            continue
        for label, entries in zip(("发布话题", "提供服务"), interfaces[path]):
            lines.append(f"  {label} ({len(entries)})")
            for name, types in entries:
                lines.append(f"    {name}  [{', '.join(types)}]")
    return "\n".join(lines)


def main(devices):
    rclpy.init(args=[])
    try:
        node = rclpy.create_node("interface_summary", start_parameter_services=False)
        deadline = time.monotonic() + 10
        previous = None
        while rclpy.ok():
            current = snapshot(node, devices)
            # 等待所有设备的发布端以及机械臂服务被发现，再确认一次快照稳定。
            ready = all(current.get(path, ([], []))[0] for path in devices)
            if ready and current["/rm_driver"][1] and current == previous:
                break
            if time.monotonic() >= deadline:
                print("接口发现超时，以下仅列出当前可见接口。")
                break
            previous = current
            time.sleep(0.3)
        if rclpy.ok():
            print(format_summary(devices, current))
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(remove_ros_args()[1:])
