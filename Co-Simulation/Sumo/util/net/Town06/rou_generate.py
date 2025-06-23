import xml.etree.ElementTree as ET
from xml.dom import minidom
import os

# --- 参数配置 ---
output_filename = "Town06_id4.rou.xml"

# 车辆类型定义
vtypes_data = {
    "Aggressive_car_type1": {
        "color": "red", "carFollowModel": "CACC", "length": "5.00", "maxSpeed": "33.419",
        "accel": "4.0", "decel": "4.5", "tau":"0.5", "lcStrategic": "1.0", "lcCooperative": "1.0",
        "lcSpeedGain": "1.0", "lcPushy": "0", "lcAssertive": "1.0",
        "lcOvertakeRight": "0", "sigma": "0.5", "lcKeepRight": "0.5"
    }, # only speed aggression

    "Aggressive_car_type2": {
        "color": "red", "carFollowModel": "CACC", "length": "5.00", "maxSpeed": "29.06",
        "accel": "2.6", "decel": "4.5", "tau":"1.0", "lcStrategic": "1.0", "lcCooperative": "0.5",
        "lcSpeedGain": "5.0", "lcPushy": "1.0", "lcAssertive": "2.0",
        "lcOvertakeRight": "1", "sigma": "0.5", "lcKeepRight": "0.1"
    }, # only lane change aggression

    "Aggressive_car_type3": {
        "color": "red", "carFollowModel": "CACC", "length": "5.00", "maxSpeed": "33.419",
        "accel": "4.0", "decel": "4.5", "tau":"0.5", "lcStrategic": "1.0", "lcCooperative": "0.5",
        "lcSpeedGain": "5.0", "lcPushy": "1.0", "lcAssertive": "5.0",
        "lcOvertakeRight": "1", "sigma": "0.5", "lcKeepRight": "0.1", "lcImpatience": "0.3"
    }, # both aggression (lane change & speed)

    "Conservative_car": {
        "color": "red","carFollowModel": "CACC", "length": "5.00", "maxSpeed": "29.06",
        "accel": "2.6", "decel": "4.5", "tau":"1.0", "lcStrategic": "1.0", "lcCooperative": "1.0",
        "lcSpeedGain": "1.0", "lcPushy": "0", "lcAssertive": "1.0",
        "lcOvertakeRight": "0", "sigma": "0.5", "lcKeepRight": "0.5"
    },

    "Human_driven_car": {
        "color": "blue","carFollowModel": "IDM", "length": "5.00", "maxSpeed": "29.06",
        "accel": "2.6", "decel": "4.5", "tau":"1.0", "lcStrategic": "1.0", "lcCooperative": "1.0",
        "lcSpeedGain": "1.0", "lcPushy": "0", "lcAssertive": "1.0",
        "lcOvertakeRight": "0", "sigma": "0.5", "lcKeepRight": "0.5"
    }
    # 你可以取消注释并添加 Normal_car 如果需要
    # "Normal_car": {
    #     "color": "yellow", "carFollowModel": "CACC", "length": "5.00", "maxSpeed": "29.06",
    #     "accel": "2.0", "decel": "4.5", "lcStrategic": "0.3", "lcCooperative": "0.7",
    #     "lcPushy": "0.3", "lcAssertive": "1.0", "lcOvertakeRight": "0", "sigma": "0.5"
    # }
}

# 路线定义
route_id = "CircularRoute"
# 单圈路线
route_edges = "-51 -52#0 -52#1 -53 -18 -19 -39 -40 5 4 -48#0 -48#1 -49 -50"
# 重复 1000 次 (注意：这会生成非常大的XML文件！)
num_loops = 1000
route_edges_repeated = (route_edges + " ") * num_loops
# 去掉最后一个多余的空格
route_edges_repeated = route_edges_repeated.strip()

# vehicles distribution in traffic flow
flows_to_generate = [
    {"id_prefix": "agg", "type": "Aggressive_car_type1", "number": 0, "period": 0.10, "begin": 0.00,
     "departLane": "random"},
    {"id_prefix": "agg", "type": "Aggressive_car_type2", "number": 0, "period": 0.10, "begin": 0.00,
     "departLane": "random"},
    {"id_prefix": "agg", "type": "Aggressive_car_type3", "number": 100, "period": 0.10, "begin": 0.00,
     "departLane": "random"},
    {"id_prefix": "non_agg", "type": "Conservative_car", "number": 0, "period": 0.10, "begin": 0.00,
     "departLane": "random", "departGap": "0.5"},
    {"id_prefix": "hum", "type": "Human_driven_car", "number": 100, "period": 0.10, "begin": 0.00,
     "departLane": "random", "departGap": "0.5"} # make sure sum of all types of vehicles is 240
    # 如果你想让某些车固定从某条道出发，可以设置 departLane 为 "0", "1" 等
    # {"id_prefix": "hum_lane0", "type": "Human_driven_car", "number": 50, "period": 0.20, "begin": 0.05, "departLane": "0"}
]

# --- XML 生成 ---

# 创建根元素
root = ET.Element("routes")
root.set("xmlns:xsi", "http://www.w3.org/2001/XMLSchema-instance")
root.set("xsi:noNamespaceSchemaLocation", "http://sumo.dlr.de/xsd/routes_file.xsd")

# 添加注释
root.append(ET.Comment(f" Generated on {ET.Comment.__module__} by Python script "))  # 简单的时间戳或标记
root.append(ET.Comment(" VTypes "))

# 添加 vType 定义
for vtype_id, attrs in vtypes_data.items():
    vtype_elem = ET.SubElement(root, "vType", id=vtype_id)
    for key, value in attrs.items():
        vtype_elem.set(key, value)

root.append(ET.Comment(" region Circular Route "))  # 保持注释结构

# 添加 route 定义 (使用重复后的边列表)
route_elem = ET.SubElement(root, "route", id=route_id, edges=route_edges_repeated) # 使用重复后的边列表

root.append(ET.Comment(" endregion "))
root.append(ET.Comment(" Vehicles (sorted by depart) "))

# 生成车辆定义
vehicle_definitions = []
for flow_config in flows_to_generate:
    if flow_config["number"] > 0:
        for i in range(flow_config["number"]):
            depart_time = flow_config["begin"] + i * flow_config["period"]
            veh_id = f"{flow_config['id_prefix']}_{i}"

            # 创建车辆元素及其属性
            veh_attrs = {
                "id": veh_id,
                "type": flow_config["type"],
                "route": route_id,
                "depart": f"{depart_time:.2f}",  # 格式化为两位小数
                "departLane": flow_config["departLane"]
                # 你还可以添加 departPos, departSpeed 等其他属性
            }
            vehicle_definitions.append(veh_attrs)

# 按出发时间排序车辆 (SUMO建议这样做，虽然不强制)
vehicle_definitions.sort(key=lambda x: float(x['depart']))

# 将排序后的车辆添加到XML树
for veh_attrs in vehicle_definitions:
    ET.SubElement(root, "vehicle", **veh_attrs)

# --- 输出到文件 ---

# 将ElementTree对象转换为字节串
xml_bytes = ET.tostring(root, encoding='utf-8', method='xml')

# 使用minidom进行美化（添加缩进和换行）
dom = minidom.parseString(xml_bytes)
pretty_xml_str = dom.toprettyxml(indent="    ", encoding='utf-8')  # 使用4个空格缩进

# 写入文件
try:
    with open(output_filename, "wb") as f:  # 以二进制写模式打开，因为pretty_xml_str是字节串
        f.write(pretty_xml_str)
    print(f"Successfully generated '{output_filename}'")
except IOError as e:
    print(f"Error writing file '{output_filename}': {e}")