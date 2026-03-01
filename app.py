import pandas as pd
from shapely import wkt
from shapely.geometry import LineString
import math
from queue import PriorityQueue
import streamlit as st

# ===================== 1. 核心節點類 =====================
class Node:
    def __init__(self, name, node_type, lon, lat):
        self.name = name
        self.node_type = node_type  # 主站/中轉站/收貨站
        self.lon = float(lon)
        self.lat = float(lat)
        self.neighbors = []
        self.weights = []

    def get_distance(self, other_node):
        """WGS84球面距離公式"""
        lon1, lat1 = math.radians(self.lon), math.radians(self.lat)
        lon2, lat2 = math.radians(other_node.lon), math.radians(other_node.lat)
        dlon = lon2 - lon1
        dlat = lat2 - lat1
        a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return 6371.0 * c

    def is_transfer_node(self):
        return self.node_type in ["主站", "中轉站"]

# ===================== 2. 路網構建類 =====================
class DroneGraph:
    def __init__(self):
        self.nodes = {}
        self.no_fly_polygons = []

    def load_nodes(self, df):
        """從 DataFrame 加載節點"""
        for _, row in df.iterrows():
            name = str(row.iloc[0]).strip()
            node_type = str(row.iloc[1]).strip()
            lon = row.iloc[2]
            lat = row.iloc[3]
            self.nodes[name] = Node(name, node_type, lon, lat)
        print(f"✅ 成功加載節點：{len(self.nodes)}個")

    def load_no_fly_zones(self, df):
        """從 DataFrame 加載禁飛區"""
        for _, row in df.iterrows():
            try:
                wkt_str = str(row.iloc[1]).strip()
                if wkt_str and wkt_str != "nan":
                    polygon = wkt.loads(wkt_str)
                    self.no_fly_polygons.append(polygon)
            except:
                continue

    def is_cross_no_fly(self, node1, node2):
        line = LineString([(node1.lon, node1.lat), (node2.lon, node2.lat)])
        return any(line.intersects(poly) for poly in self.no_fly_polygons)

    def build_edges(self, df):
        """從 DataFrame 構建鏈路"""
        edge_count = 0
        for _, row in df.iterrows():
            start_name = str(row.iloc[0]).strip()
            end_name = str(row.iloc[1]).strip()
            max_dist = float(row.iloc[2])
            if start_name not in self.nodes or end_name not in self.nodes:
                print(f"⚠️ 跳過無效鏈路：{start_name} ↔ {end_name}")
                continue
            start_node = self.nodes[start_name]
            end_node = self.nodes[end_name]
            actual_dist = start_node.get_distance(end_node)
            if self.is_cross_no_fly(start_node, end_node):
                print(f"❌ 跳過禁飛鏈路：{start_name} ↔ {end_name}")
                continue
            weight = actual_dist * 1.1 if ("漁港" in start_name or "漁港" in end_name) else actual_dist
            start_node.neighbors.append(end_name)
            start_node.weights.append(weight)
            end_node.neighbors.append(start_name)
            end_node.weights.append(weight)
            edge_count += 1
        print(f"✅ 成功加載鏈路：{edge_count}條")

# ===================== 3. 分層搜尋演算法 =====================
def layered_shortest_path(graph, start_name, end_name):
    if start_name not in graph.nodes or end_name not in graph.nodes:
        return [], 0.0, []
    start_node = graph.nodes[start_name]
    end_node = graph.nodes[end_name]

    # 步驟1：檢查直連
    if end_name in start_node.neighbors:
        seg_dist = start_node.get_distance(end_node)
        if start_node.node_type == "收貨站" and end_node.node_type == "收貨站":
            if seg_dist <= 12:
                return [start_name, end_name], seg_dist, [f"{start_name}→{end_name}：✅ 符合12km（{seg_dist:.2f}km）"]
        elif (start_node.node_type == "收貨站" and end_node.is_transfer_node()) or (end_node.node_type == "收貨站" and start_node.is_transfer_node()):
            if seg_dist <= 6:
                return [start_name, end_name], seg_dist, [f"{start_name}→{end_name}：✅ 符合6km（{seg_dist:.2f}km）"]
        elif start_node.is_transfer_node() and end_node.is_transfer_node():
            if seg_dist <= 12:
                return [start_name, end_name], seg_dist, [f"{start_name}→{end_name}：✅ 符合12km（{seg_dist:.2f}km）"]

    # 步驟2：提取中轉鄰居
    start_transfer_neighbors = [n for n in start_node.neighbors if graph.nodes[n].is_transfer_node()]
    end_transfer_neighbors = [n for n in end_node.neighbors if graph.nodes[n].is_transfer_node()]
    if not start_transfer_neighbors or not end_transfer_neighbors:
        return [], 0.0, []

    # 步驟3：搜尋中轉組合
    all_candidate_paths = []
    for Ti in start_transfer_neighbors:
        for Tj in end_transfer_neighbors:
            ti_to_tj_path, ti_to_tj_weight, _ = a_star_simple(graph, Ti, Tj, max_path_length=10)
            if not ti_to_tj_path:
                continue
            full_path = [start_name] + ti_to_tj_path + [end_name]
            total_dist = 0.0
            total_weight = 0.0
            s_to_ti_dist = start_node.get_distance(graph.nodes[Ti])
            total_dist += s_to_ti_dist
            total_weight += s_to_ti_dist * 1.1 if ("漁港" in start_name or "漁港" in Ti) else s_to_ti_dist
            for i in range(len(ti_to_tj_path)-1):
                n1 = graph.nodes[ti_to_tj_path[i]]
                n2 = graph.nodes[ti_to_tj_path[i+1]]
                d = n1.get_distance(n2)
                total_dist += d
                total_weight += d * 1.1 if ("漁港" in n1.name or "漁港" in n2.name) else d
            tj_to_d_dist = graph.nodes[Tj].get_distance(end_node)
            total_dist += tj_to_d_dist
            total_weight += tj_to_d_dist * 1.1 if ("漁港" in Tj or "漁港" in end_name) else tj_to_d_dist
            all_candidate_paths.append((full_path, total_weight, total_dist))

    # 步驟4：篩選合法路徑
    valid_paths = []
    for path, g_val, total_dist in all_candidate_paths:
        valid = True
        if len(path) > 2:
            for node_name in path[1:-1]:
                node = graph.nodes[node_name]
                if not node.is_transfer_node():
                    valid = False
                    break
        if not valid:
            continue
        segment_info = []
        segment_valid = True
        for i in range(len(path)-1):
            n1 = graph.nodes[path[i]]
            n2 = graph.nodes[path[i+1]]
            d = round(n1.get_distance(n2), 2)
            if n1.node_type == "收貨站" and n2.is_transfer_node():
                if d > 6:
                    segment_valid = False
                    segment_info.append(f"{path[i]}→{path[i+1]}：❌ 超6km（{d}km）")
                else:
                    segment_info.append(f"{path[i]}→{path[i+1]}：✅ 符合6km（{d}km）")
            elif n2.node_type == "收貨站" and n1.is_transfer_node():
                if d > 6:
                    segment_valid = False
                    segment_info.append(f"{path[i]}→{path[i+1]}：❌ 超6km（{d}km）")
                else:
                    segment_info.append(f"{path[i]}→{path[i+1]}：✅ 符合6km（{d}km）")
            elif n1.is_transfer_node() and n2.is_transfer_node():
                if d > 12:
                    segment_valid = False
                    segment_info.append(f"{path[i]}→{path[i+1]}：❌ 超12km（{d}km）")
                else:
                    segment_info.append(f"{path[i]}→{path[i+1]}：✅ 符合12km（{d}km）")
        if not segment_valid:
            continue
        valid_paths.append((path, g_val, total_dist, segment_info))
    if valid_paths:
        valid_paths.sort(key=lambda x: x[1])
        return valid_paths[0][0], valid_paths[0][1], valid_paths[0][3]
    else:
        return [], 0.0, []

def a_star_simple(graph, start_name, end_name, max_path_length=10):
    if start_name not in graph.nodes or end_name not in graph.nodes:
        return [], 0.0, []
    start_node = graph.nodes[start_name]
    end_node = graph.nodes[end_name]
    open_queue = PriorityQueue()
    open_queue.put((0.0, start_name, [start_name], 0.0))
    iteration_count = 0
    max_iterations = 10000
    while not open_queue.empty():
        if iteration_count >= max_iterations:
            break
        f_val, current_name, path, g_val = open_queue.get()
        iteration_count += 1
        if current_name == end_name:
            return path, g_val, []
        if len(path) >= max_path_length:
            continue
        current_node = graph.nodes[current_name]
        for i, neighbor_name in enumerate(current_node.neighbors):
            if neighbor_name in path:
                continue
            neighbor_node = graph.nodes[neighbor_name]
            new_g = g_val + current_node.weights[i]
            new_f = new_g + neighbor_node.get_distance(end_node)
            new_path = path.copy()
            new_path.append(neighbor_name)
            open_queue.put((new_f, neighbor_name, new_path, new_g))
    return [], 0.0, []

# ===================== 4. Streamlit 網頁介面 =====================
st.title("📌 無人機路徑規劃（網頁版 | 分層搜尋）")
st.markdown("先直連、再中轉，高效規劃合法路徑")

# 上傳檔案區域
st.subheader("1. 上傳數據檔案")
nodes_file = st.file_uploader("上傳 nodes.csv", type="csv")
edges_file = st.file_uploader("上傳 edges_constraint.csv", type="csv")
nofly_file = st.file_uploader("上傳 no_fly_zones.csv", type="csv")

graph = DroneGraph()
if nodes_file and edges_file and nofly_file:
    df_nodes = pd.read_csv(nodes_file, encoding='utf-8')
    df_edges = pd.read_csv(edges_file, encoding='utf-8')
    df_nofly = pd.read_csv(nofly_file, encoding='utf-8')
    graph.load_nodes(df_nodes)
    graph.load_no_fly_zones(df_nofly)
    graph.build_edges(df_edges)
    st.success(f"✅ 數據加載完成：共 {len(graph.nodes)} 個節點")

    # 起點/終點選擇
    st.subheader("2. 選擇起點與終點")
    node_names = sorted(graph.nodes.keys())
    start_name = st.selectbox("起點（主站/中轉站/收貨站）", node_names)
    end_name = st.selectbox("終點（主站/中轉站/收貨站）", node_names)

    # 規劃按鈕
    if st.button("📌 規劃最優路徑（分層搜尋）"):
        if start_name == end_name:
            st.info("ℹ️ 起點與終點相同，無需規劃")
        else:
            path, total_weight, segment_info = layered_shortest_path(graph, start_name, end_name)
            if path:
                total_dist = 0.0
                segment_distances = []
                for i in range(len(path)-1):
                    n1 = graph.nodes[path[i]]
                    n2 = graph.nodes[path[i+1]]
                    d = round(n1.get_distance(n2), 2)
                    total_dist += d
                    segment_distances.append(f"{path[i]}({n1.node_type})→{path[i+1]}({n2.node_type}): {d}km")
                start_type = graph.nodes[start_name].node_type
                end_type = graph.nodes[end_name].node_type
                has_transfer = len(path) > 2
                dist_status = "✅ 符合" if (start_type != "收貨站" or end_type != "收貨站" or has_transfer or total_dist <= 12) else "❌ 超距（直連需≤12km）"
                st.success("✅ 路徑規劃成功！")
                st.markdown(f"**最優路徑**：{' → '.join(path)}")
                st.markdown(f"**各段里程**：")
                for seg in segment_distances:
                    st.write(f"- {seg}")
                st.markdown(f"**各段規則校驗**：")
                for seg in segment_info:
                    st.write(f"- {seg}")
                st.markdown(f"**總里程**：{round(total_dist, 2)} km | **總燃料權重**：{round(total_weight, 2)}")
                st.markdown(f"**規則校驗**：{dist_status}")
            else:
                st.error("❌ 規劃失敗：無合法路徑")
else:
    st.warning("⚠️ 請上傳全部三個 CSV 檔案（nodes.csv / edges_constraint.csv / no_fly_zones.csv）")