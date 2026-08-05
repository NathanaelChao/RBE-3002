from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
import re 

path = (Path())
# print(test)
file_path = 'path.txt'

# with open(file_path, 'r') as f:
#     for line in f:
#         # You often want to remove the trailing newline character
        
#         pose = (PoseStamped())
#         # print(pose)

#         coords = (re.split(r'[, ]+', line.strip()))
#         try: 
#             coords = [float(coord) for coord in coords]
#             # print(coords)
#             pose.pose.position.x = coords[0]
#             pose.pose.position.y = coords[1]
#             pose.pose.position.z = coords[2]
#             pose.pose.orientation.x = coords[3]
#             pose.pose.orientation.y = coords[4]
#             pose.pose.orientation.z = coords[5]
#             pose.pose.orientation.w = coords[6]

#             path.poses.append(pose)
#         except Exception as e: 
#             print(e)
#             continue

# print(path)


from pathlib import Path 
import os

pathfile = os.path.join(Path.home(), 'path.txt')

filename = pathfile

try:
    # Try to open the file for reading
    with open(filename, 'r') as f:
        for line in f:
            # You often want to remove the trailing newline character
            # print(line)
            pose = (PoseStamped())
            # print(pose)
            coords = (re.split(r'[, ]+', line.strip()))
            try: 
                coords = [float(coord) for coord in coords]
                # print(coords)
                pose.pose.position.x = coords[0]
                pose.pose.position.y = coords[1]
                pose.pose.position.z = coords[2]
                pose.pose.orientation.x = coords[3]
                pose.pose.orientation.y = coords[4]
                pose.pose.orientation.z = coords[5]
                pose.pose.orientation.w = coords[6]

                path.poses.append(pose)
            except Exception as e: 
                print(e)
                continue
except FileNotFoundError:
    # If the file doesn't exist, create it by opening in write mode ('w')
    print(f"File '{filename}' not found. Creating a new file.")
    with open(filename, 'w') as f:
        f.write("This is newly created content.")
        print(f"File '{filename}' created and written to.")
