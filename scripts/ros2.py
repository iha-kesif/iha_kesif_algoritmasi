#!/usr/bin/env python3
"""
ROS2 Development Helper Tool (Python)

Özellikler:
- Tüm topic'leri listele
- Topic mesaj tipini ve alanlarını (format) göster
- İstenilen topic'i dinle (echo)

Kullanım örnekleri:
    python3 ros2_dev_tool.py list
    python3 ros2_dev_tool.py info /tf
    python3 ros2_dev_tool.py echo /camera/image_raw

ROS2 ortamını source etmeyi unutma:
    source /opt/ros/humble/setup.bash
veya kendi workspace'ini:
    source ~/ws/install/setup.bash
"""

import argparse
import sys
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node

from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict


# -----------------------------------------------------------
# Yardımcı Node
# -----------------------------------------------------------

class IntrospectorNode(Node):
    def __init__(self):
        super().__init__("ros2_dev_introspector")

    # --- Topic listesi ve tipleri ---
    def get_topics_and_types(self) -> List[Tuple[str, List[str]]]:
        # [(topic_name, [type1, type2, ...]), ...]
        return self.get_topic_names_and_types()

    # --- Topic için mesaj tipi string'ini bul ---
    def get_topic_type(self, topic_name: str) -> str:
        topics = dict(self.get_topic_names_and_types())
        types = topics.get(topic_name)
        if not types:
            raise ValueError(f"Topic bulunamadı: {topic_name}")
        if len(types) > 1:
            self.get_logger().warn(
                f"Topic {topic_name} birden fazla tipe sahip: {types}. "
                f"İlk tipi kullanacağım: {types[0]}"
            )
        return types[0]


# -----------------------------------------------------------
# Mesaj tipi introspection (alanları gösterme)
# -----------------------------------------------------------

def describe_message_type(type_str: str) -> Dict:
    """
    Mesaj tipini (ör: 'geometry_msgs/msg/PoseStamped') alır,
    alan isimleri ve tiplerini döndürür.
    """
    msg_cls = get_message(type_str)

    # Modern rosidl mesajları __slots__ ve SLOT_TYPES içerir
    slots = getattr(msg_cls, "__slots__", [])
    slot_types = getattr(msg_cls, "SLOT_TYPES", [])

    fields = []
    for name, ftype in zip(slots, slot_types):
        # name "_position" gibi ise baştaki "_" kaldır
        clean_name = name.lstrip("_")
        fields.append({
            "name": clean_name,
            "type": str(ftype),
        })

    return {
        "type": type_str,
        "fields": fields,
    }


def print_message_description(desc: Dict):
    print(f"\nMesaj tipi: {desc['type']}")
    print("-" * 60)
    if not desc["fields"]:
        print("Alan bilgisi bulunamadı (bu tip özel olabilir).")
        return

    for f in desc["fields"]:
        print(f"{f['name']:25s} : {f['type']}")
    print("-" * 60)


# -----------------------------------------------------------
# Echo (dinleme) kısmı
# -----------------------------------------------------------

class EchoNode(Node):
    def __init__(self, topic_name: str, type_str: str):
        super().__init__("ros2_dev_echo")

        self.topic_name = topic_name
        self.type_str = type_str

        msg_cls = get_message(type_str)

        self.get_logger().info(
            f"Topic dinleniyor: [{topic_name}] ({type_str})"
        )

        self.sub = self.create_subscription(
            msg_cls,
            topic_name,
            self.callback,
            10,
        )

    def callback(self, msg):
        try:
            # Ordered dict'e çevirip daha okunabilir yazdır
            data = message_to_ordereddict(msg)
            print("---- MESSAGE ----")
            _pretty_print_dict(data)
        except Exception:
            # Eğer convert patlarsa normal string bas
            print("---- MESSAGE (raw) ----")
            print(msg)


def _pretty_print_dict(d, indent: int = 0):
    """Basit pretty print"""
    pad = "  " * indent
    if isinstance(d, dict):
        for k, v in d.items():
            if isinstance(v, (dict, list)):
                print(f"{pad}{k}:")
                _pretty_print_dict(v, indent + 1)
            else:
                print(f"{pad}{k}: {v}")
    elif isinstance(d, list):
        for i, v in enumerate(d):
            print(f"{pad}- [{i}]")
            _pretty_print_dict(v, indent + 1)
    else:
        print(f"{pad}{d}")


# -----------------------------------------------------------
# Komutlar
# -----------------------------------------------------------

def cmd_list(args):
    rclpy.init()
    node = IntrospectorNode()

    topics = node.get_topics_and_types()
    if not topics:
        print("Hiçbir topic bulunamadı.")
    else:
        print("Topic listesi (topic_name : [types])")
        print("-" * 60)
        for name, types in sorted(topics):
            types_str = ", ".join(types)
            print(f"{name:40s} : {types_str}")
    node.destroy_node()
    rclpy.shutdown()


def cmd_info(args):
    topic_name = args.topic
    rclpy.init()
    node = IntrospectorNode()
    try:
        type_str = node.get_topic_type(topic_name)
    except ValueError as e:
        print(e)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    print(f"Topic: {topic_name}")
    print(f"Mesaj tipi: {type_str}")
    desc = describe_message_type(type_str)
    print_message_description(desc)

    node.destroy_node()
    rclpy.shutdown()


def cmd_echo(args):
    topic_name = args.topic
    rclpy.init()
    introspector = IntrospectorNode()
    try:
        type_str = introspector.get_topic_type(topic_name)
    except ValueError as e:
        print(e)
        introspector.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    introspector.destroy_node()

    echo_node = EchoNode(topic_name, type_str)
    try:
        rclpy.spin(echo_node)
    except KeyboardInterrupt:
        echo_node.get_logger().info("Kapatılıyor...")
    finally:
        echo_node.destroy_node()
        rclpy.shutdown()


# -----------------------------------------------------------
# Argparse / main
# -----------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="ROS2 Geliştirme Yardımcı Aracı (Python)"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    # list
    p_list = subparsers.add_parser("list", help="Tüm topicleri listele")
    p_list.set_defaults(func=cmd_list)

    # info
    p_info = subparsers.add_parser(
        "info", help="Bir topic'in mesaj formatını göster"
    )
    p_info.add_argument("topic", help="Topic adı (ör: /tf)")
    p_info.set_defaults(func=cmd_info)

    # echo
    p_echo = subparsers.add_parser(
        "echo", help="Bir topic'i dinle (echo)"
    )
    p_echo.add_argument("topic", help="Topic adı (ör: /odom)")
    p_echo.set_defaults(func=cmd_echo)

    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
