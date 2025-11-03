#!/usr/bin/env python3
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def inspect_bag(bag_path):
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    reader.open(storage_options, converter_options)
    
    # Get topics
    topics = reader.get_all_topics_and_types()
    print("\nTopics in bag:")
    for topic in topics:
        print(f"  - {topic.name} ({topic.type})")
    
    # Count messages
    message_count = 0
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        message_count += 1
        if message_count <= 5:
            print(f"\nMessage {message_count}:")
            print(f"  Topic: {topic}")
            print(f"  Timestamp: {timestamp}")
    
    print(f"\nTotal messages: {message_count}")
    del reader

if __name__ == '__main__':
    import sys
    bag_path = sys.argv[1] if len(sys.argv) > 1 else 'thermal_bag'
    inspect_bag(bag_path)
