import boto3
import json
# from ortools.constraint_solver import routing_enums, pywrapcp
from ortools.constraint_solver import routing_enums_pb2, pywrapcp

# AWSの設定
AWS_REGION = "ap-northeast-1"
ROUTE_CALCULATOR = "MyRouteCalculator"

client = boto3.client("location", region_name=AWS_REGION)

# 住所リスト（例: 東京駅 → 新宿駅 → 渋谷駅 → 池袋駅）
locations = [
    {"name": "東京駅", "lat": 35.681236, "lng": 139.767125},
    {"name": "新宿駅", "lat": 35.689592, "lng": 139.700413},
    {"name": "渋谷駅", "lat": 35.658033, "lng": 139.701635},
    {"name": "池袋駅", "lat": 35.728926, "lng": 139.711052},
]

# ルート計算用の地点リスト
waypoints = [{"Latitude": loc["lat"], "Longitude": loc["lng"]} for loc in locations]

# AWS Route Calculator を使って距離と時間を取得
def get_travel_times(locations):
    """AWS Location Service を使用して地点間の移動時間（秒）を取得"""
    num_locations = len(locations)
    time_matrix = [[0] * num_locations for _ in range(num_locations)]

    for i in range(num_locations):
        for j in range(num_locations):
            if i == j:
                continue  # 同じ地点間の移動は不要
            response = client.calculate_route(
                CalculatorName=ROUTE_CALCULATOR,
                DeparturePosition=[locations[i]["lng"], locations[i]["lat"]],
                DestinationPosition=[locations[j]["lng"], locations[j]["lat"]],
                TravelMode="Car"
            )
            time_matrix[i][j] = response["Summary"]["DurationSeconds"]

    return time_matrix

# 移動時間マトリックスを取得
time_matrix = get_travel_times(locations)

# 時間マトリックスの表示
print("Time Matrix (seconds):")
for row in time_matrix:
    print(row)
