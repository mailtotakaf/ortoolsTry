import googlemaps
# from ortools.constraint_solver import routing_enums
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp
from datetime import datetime
import math

# =========================================
# 1. サンプルデータの準備
# =========================================
# 例として車両が出発するデポ(車庫)の住所を定義
DEPOT_ADDRESS = "東京都庁"

# 乗客リクエスト情報
requests = [
    {
        "pickup_address": "東京駅",
        "dropoff_address": "新宿駅",
        "earliest_pickup": "2025-02-25 09:00:00",
        "latest_pickup":   "2025-02-25 09:30:00",
    },
    {
        "pickup_address": "渋谷駅",
        "dropoff_address": "池袋駅",
        "earliest_pickup": "2025-02-25 10:00:00",
        "latest_pickup":   "2025-02-25 10:30:00",
    },
    # 必要に応じて追加...
]

# Google Maps APIキーをセット
API_KEY = "AIzaSyAZu_s_GeKnHaOgmNWslyXUDJncAdrxomw"
gmaps = googlemaps.Client(key=API_KEY)

# =========================================
# 2. ジオコーディングで各住所を緯度経度に変換 (住所文字列 → (lat, lng))
#    すでに緯度経度が分かっている場合はこの工程はスキップ可能
# =========================================
def geocode(address):
    geocode_result = gmaps.geocode(address)
    if not geocode_result:
        raise ValueError(f"Geocoding failed for address: {address}")
    location = geocode_result[0]["geometry"]["location"]
    return (location["lat"], location["lng"])

# デポを含め、ピックアップ＆ドロップ地点それぞれをリスト化
locations = []
location_types = []  # "depot", "pickup", "dropoff" などを管理してもOK
time_windows = []    # 各地点の時間窓 (earliest, latest)を入れる

# 最初にデポを追加
depot_latlng = geocode(DEPOT_ADDRESS)
locations.append(depot_latlng)
location_types.append("depot")
# デポの時間窓: 車の出発可能時刻から非常に遅い時間まで、と広くとる
time_windows.append((0, 999999999))


# ピックアップ＆ドロップを順に追加
for req in requests:
    # pickup
    pickup_latlng = geocode(req["pickup_address"])
    locations.append(pickup_latlng)
    location_types.append("pickup")

    # earliest_pickup, latest_pickup をUnix時間 or 分単位などに変換
    fmt = "%Y-%m-%d %H:%M:%S"
    earliest = int(datetime.strptime(req["earliest_pickup"], fmt).timestamp())
    latest   = int(datetime.strptime(req["latest_pickup"], fmt).timestamp())
    # 今回は「ピックアップ地点での到着時間窓」として設定
    time_windows.append((earliest, latest))

    # dropoff
    dropoff_latlng = geocode(req["dropoff_address"])
    locations.append(dropoff_latlng)
    location_types.append("dropoff")
    # ドロップオフ地点は「ピックアップより後ならいつでもよい」として広めに設定 (例)
    # 本来は「到着希望時刻」があればそれに合わせて調整する
    time_windows.append((earliest, latest+3600*3)) # ピックアップ後3時間以内など適当

# =========================================
# 2.5 時間窓の調整（バッファを追加）
# =========================================
# buffer_time = 900  # 15分のバッファ (秒単位)

# for i in range(len(time_windows)):
#     tw_start, tw_end = time_windows[i]
#     time_windows[i] = (max(0, tw_start - buffer_time), tw_end + buffer_time)
buffer_time = 900  # 15分 (900秒)

for i in range(len(time_windows)):
    tw_start, tw_end = time_windows[i]
    adjusted_tw_start = max(0, tw_start - buffer_time)
    adjusted_tw_end = max(adjusted_tw_start, tw_end + buffer_time)  # tw_start が tw_end を超えないように調整
    time_windows[i] = (adjusted_tw_start, adjusted_tw_end)


print("Updated Time Windows:")
for i, (tw_start, tw_end) in enumerate(time_windows):
    print(f"  Location {i}: {tw_start} - {tw_end}")


# =========================================
# 3. Distance Matrix の取得
#    全地点間の移動時間を2次元リストで作成
# =========================================
def create_time_matrix(locations):
    distance_matrix_result = gmaps.distance_matrix(
        locations, locations, mode="driving",
        departure_time=int(datetime(2025, 2, 25, 9, 0, 0).timestamp())
    )

    n = len(locations)
    time_matrix = [[0] * n for _ in range(n)]

    for i in range(n):
        row = distance_matrix_result["rows"][i]["elements"]
        for j in range(n):
            if row[j]["status"] == "OK":
                travel_time = row[j].get("duration_in_traffic", row[j]["duration"])["value"]
                time_matrix[i][j] = max(travel_time, 1)  # 最小1秒を保証
            else:
                time_matrix[i][j] = 1800  # 30分に短縮 (元は3時間)
            
    # 🔥 デバッグ出力
    print("\n===== Time Matrix (移動時間) =====")
    for row in time_matrix:
        print("でばっぐrow：", row)
    print("================================\n")

    return time_matrix


time_matrix = create_time_matrix(locations)

print("Time Matrixっす:")
for row in time_matrix:
    print(row)

# =========================================
# 4. OR-Tools を使って経路最適化 (時間窓制約つき)
# =========================================

def solve_vrp_with_time_windows(time_matrix, time_windows):
    """time_matrix: i→jまでの移動にかかる秒数を格納した2次元配列
       time_windows: [(start, end), ...] 各地点の時間窓(Unix秒)
    """
    num_locations = len(time_matrix)
    depot_index = 0  # 今回は locations[0] をデポとして扱う

    # ルートは1台の車両でまわす (必要に応じて拡張可)
    num_vehicles = 1

    # RoutingIndexManager: ノード(地点)をインデックス管理する
    manager = pywrapcp.RoutingIndexManager(num_locations, num_vehicles, depot_index)

    # RoutingModel を作成
    routing = pywrapcp.RoutingModel(manager)

    # コールバック関数: 移動時間を返す
    def time_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node   = manager.IndexToNode(to_index)
        return time_matrix[from_node][to_node]

    transit_callback_index = routing.RegisterTransitCallback(time_callback)

    # 移動コストとして上記コールバックを設定
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    # 時間の次元を作成(単位は秒)
    routing.AddDimension(
        transit_callback_index,
        3600 * 6,  # 最大待機時間を6時間に増やす
        3600 * 24,  # ルート全体の最大累積時間を24時間に増やす
        False,
        "Time"
    )

    time_dimension = routing.GetDimensionOrDie("Time")

    # 各地点の時間窓を設定
    # for location_idx, (tw_start, tw_end) in enumerate(time_windows):
    #     index = manager.NodeToIndex(location_idx)
    #     time_dimension.CumulVar(index).SetRange(max(0, tw_start), tw_end + 1800)  # 30分の余裕を追加
    for location_idx, (tw_start, tw_end) in enumerate(time_windows):
        index = manager.NodeToIndex(location_idx)
        relaxed_tw_start = max(0, tw_start - 1800)  # 30分前倒し
        relaxed_tw_end = max(tw_end + 3600, relaxed_tw_start)  # 1時間余裕を追加

        print(f"Location {location_idx} | Original TW: ({tw_start}, {tw_end}) | Relaxed TW: ({relaxed_tw_start}, {relaxed_tw_end})")

        if relaxed_tw_start > relaxed_tw_end:
            print(f"🚨 エラー: {location_idx} の時間窓が矛盾しています")
            continue  # 矛盾があればスキップする

        time_dimension.CumulVar(index).SetRange(relaxed_tw_start, relaxed_tw_end)

    # 最適化の戦略などのパラメータを設定
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        # routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
        # routing_enums_pb2.FirstSolutionStrategy.SAVINGS
        routing_enums_pb2.FirstSolutionStrategy.AUTOMATIC
    )
    search_parameters.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    )
    search_parameters.time_limit.seconds = 30  # 最大探索時間

    # 解を検索
    solution = routing.SolveWithParameters(search_parameters)
    if solution:
        # 結果のルートを出力
        index = routing.Start(0)
        route_plan = []
        while not routing.IsEnd(index):
            node_index = manager.IndexToNode(index)
            time_var = time_dimension.CumulVar(index)
            arrival_time = solution.Value(time_var)

            route_plan.append((node_index, arrival_time))
            index = solution.Value(routing.NextVar(index))

        # 最後のノード
        node_index = manager.IndexToNode(index)
        time_var = time_dimension.CumulVar(index)
        arrival_time = solution.Value(time_var)
        route_plan.append((node_index, arrival_time))

        return route_plan
    else:
        print("No solution found.")
        return None


print("Time Windows:")
for i, (tw_start, tw_end) in enumerate(time_windows):
    print(f"  Location {i}: {tw_start} - {tw_end}")
    if tw_start > tw_end:
        print(f"  🚨 エラー: {i} の時間窓が矛盾しています")


solution_route = solve_vrp_with_time_windows(time_matrix, time_windows)

# =========================================
# 5. 結果を解釈・出力
# =========================================
if solution_route is not None:
    print("Route:")
    for node_index, arr_time in solution_route:
        latlng = locations[node_index]
        tw = time_windows[node_index]
        print(f" Node {node_index} | latlng={latlng} | "
              f"ArrivalTime(unix)={arr_time} | TimeWindow={tw}")
else:
    print("解が見つかりませんでした。")
