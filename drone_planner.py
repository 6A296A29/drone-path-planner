import pandas as pd
from shapely import wkt
from shapely.geometry import LineString
import tkinter as tk
from tkinter import ttk, messagebox
import math
from queue import PriorityQueue

# ===================== 1. 核心节点类 =====================
class Node:
    def __init__(self, name, node_type, lon, lat):
        self.name = name
        self.node_type = node_type  # 主站/中轉站/收貨站
        self.lon = float(lon)
        self.lat = float(lat)
        self.neighbors = []
        self.weights = []

    def get_distance(self, other_node):
        """WGS84球面距离公式"""
        lon1, lat1 = math.radians(self.lon), math.radians(self.lat)
        lon2, lat2 = math.radians(other_node.lon), math.radians(other_node.lat)
        dlon = lon2 - lon1
        dlat = lat2 - lat1
        a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return 6371.0 * c

    def is_transfer_node(self):
        return self.node_type in ["主站", "中轉站"]

# ===================== 2. 路网构建类 =====================
class DroneGraph:
    def __init__(self):
        self.nodes = {}
        self.no_fly_polygons = []

    def load_nodes(self, csv_path):
        try:
            df = pd.read_csv(csv_path, encoding='utf-8')
            for _, row in df.iterrows():
                name = str(row.iloc[0]).strip()
                node_type = str(row.iloc[1]).strip()
                lon = row.iloc[2]
                lat = row.iloc[3]
                self.nodes[name] = Node(name, node_type, lon, lat)
            print(f"✅ 成功加载节点：{len(self.nodes)}个")
            return True
        except Exception as e:
            messagebox.showerror("节点加载错误", f"读取nodes.csv失败：{str(e)}")
            return False

    def load_no_fly_zones(self, csv_path):
        try:
            df = pd.read_csv(csv_path, encoding='utf-8')
            for _, row in df.iterrows():
                try:
                    wkt_str = str(row.iloc[1]).strip()
                    if wkt_str and wkt_str != "nan":
                        polygon = wkt.loads(wkt_str)
                        self.no_fly_polygons.append(polygon)
                except:
                    continue
            return True
        except Exception as e:
            messagebox.showwarning("禁飞区加载警告", f"读取no_fly_zones.csv失败：{str(e)}")
            return True

    def is_cross_no_fly(self, node1, node2):
        line = LineString([(node1.lon, node1.lat), (node2.lon, node2.lat)])
        return any(line.intersects(poly) for poly in self.no_fly_polygons)

    def build_edges(self, constraint_csv):
        try:
            df_constraint = pd.read_csv(constraint_csv, encoding='utf-8')
            edge_count = 0
            for _, row in df_constraint.iterrows():
                start_name = str(row.iloc[0]).strip()
                end_name = str(row.iloc[1]).strip()
                max_dist = float(row.iloc[2])
                if start_name not in self.nodes or end_name not in self.nodes:
                    print(f"⚠️ 跳过无效链路：{start_name} ↔ {end_name}")
                    continue
                start_node = self.nodes[start_name]
                end_node = self.nodes[end_name]
                actual_dist = start_node.get_distance(end_node)
                if self.is_cross_no_fly(start_node, end_node):
                    print(f"❌ 跳过禁飞链路：{start_name} ↔ {end_name}")
                    continue
                weight = actual_dist * 1.1 if ("漁港" in start_name or "漁港" in end_name) else actual_dist
                start_node.neighbors.append(end_name)
                start_node.weights.append(weight)
                end_node.neighbors.append(start_name)
                end_node.weights.append(weight)
                edge_count += 1
            print(f"✅ 成功加载链路：{edge_count}条")
            return True
        except Exception as e:
            messagebox.showerror("链路加载错误", f"读取edges_constraint.csv失败：{str(e)}")
            return False

# ===================== 3. 分层搜索算法（核心：先直连，再中转） =====================
def layered_shortest_path(graph, start_name, end_name):
    if start_name not in graph.nodes or end_name not in graph.nodes:
        return [], 0.0, []

    start_node = graph.nodes[start_name]
    end_node = graph.nodes[end_name]

    # 步骤1：检查是否直连
    if end_name in start_node.neighbors:
        seg_dist = start_node.get_distance(end_node)
        # 收貨站 ↔ 收貨站 ≤12km
        if start_node.node_type == "收貨站" and end_node.node_type == "收貨站":
            if seg_dist <= 12:
                return [start_name, end_name], seg_dist, [f"{start_name}→{end_name}：✅ 符合12km（{seg_dist:.2f}km）"]
        # 收貨站 ↔ 中轉站 ≤6km
        elif (start_node.node_type == "收貨站" and end_node.is_transfer_node()) or \
             (end_node.node_type == "收貨站" and start_node.is_transfer_node()):
            if seg_dist <= 6:
                return [start_name, end_name], seg_dist, [f"{start_name}→{end_name}：✅ 符合6km（{seg_dist:.2f}km）"]
        # 中轉站 ↔ 中轉站 ≤12km
        elif start_node.is_transfer_node() and end_node.is_transfer_node():
            if seg_dist <= 12:
                return [start_name, end_name], seg_dist, [f"{start_name}→{end_name}：✅ 符合12km（{seg_dist:.2f}km）"]

    # 步骤2：提取起点/终点的中转邻居
    start_transfer_neighbors = [n for n in start_node.neighbors if graph.nodes[n].is_transfer_node()]
    if not start_transfer_neighbors:
        print("❌ 起点没有可连接的中转站")
        return [], 0.0, []

    end_transfer_neighbors = [n for n in end_node.neighbors if graph.nodes[n].is_transfer_node()]
    if not end_transfer_neighbors:
        print("❌ 终点没有可连接的中转站")
        return [], 0.0, []

    # 步骤3：遍历所有中转组合，找最短路径
    all_candidate_paths = []
    for Ti in start_transfer_neighbors:
        for Tj in end_transfer_neighbors:
            print(f"🔍 尝试分层路径：{start_name} → {Ti} → ... → {Tj} → {end_name}")
            ti_to_tj_path, ti_to_tj_weight, _ = a_star_simple(graph, Ti, Tj, max_path_length=10)
            if not ti_to_tj_path:
                print(f"❌ 无法从 {Ti} 连到 {Tj}，跳过这组")
                continue

            # 组装完整路径
            full_path = [start_name] + ti_to_tj_path + [end_name]
            # 计算总里程和权重
            total_dist = 0.0
            total_weight = 0.0
            # S→Ti
            s_to_ti_dist = start_node.get_distance(graph.nodes[Ti])
            total_dist += s_to_ti_dist
            total_weight += s_to_ti_dist * 1.1 if ("漁港" in start_name or "漁港" in Ti) else s_to_ti_dist
            # Ti→Tj
            for i in range(len(ti_to_tj_path)-1):
                n1 = graph.nodes[ti_to_tj_path[i]]
                n2 = graph.nodes[ti_to_tj_path[i+1]]
                d = n1.get_distance(n2)
                total_dist += d
                total_weight += d * 1.1 if ("漁港" in n1.name or "漁港" in n2.name) else d
            # Tj→D
            tj_to_d_dist = graph.nodes[Tj].get_distance(end_node)
            total_dist += tj_to_d_dist
            total_weight += tj_to_d_dist * 1.1 if ("漁港" in Tj or "漁港" in end_name) else tj_to_d_dist

            all_candidate_paths.append((full_path, total_weight, total_dist))

    # 步骤4：筛选合法路径
    valid_paths = []
    for path, g_val, total_dist in all_candidate_paths:
        valid = True
        if len(path) > 2:
            for node_name in path[1:-1]:
                node = graph.nodes[node_name]
                if not node.is_transfer_node():
                    print(f"⚠️ 路径违规（中转节点是收货站）：{' → '.join(path)} | 违规节点：{node_name}")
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
        best_path, best_g, best_dist, segment_info = valid_paths[0]
        return best_path, best_g, segment_info
    else:
        return [], 0.0, []

# ===================== 4. 简化版A*（仅找中转站间最短路径） =====================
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

# ===================== 5. 图形界面（修复按钮NoneType错误） =====================
class PathPlannerGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("无人机路径规划（分层搜索 | 高效版）")
        self.root.geometry("1500x960")
        self.graph = DroneGraph()
        self.all_node_names = []

        # 样式配置
        self.style = ttk.Style()
        self.style.configure("Accent.TButton", font=("Microsoft YaHei", 10))
        self.style.configure("Title.TLabel", font=("Microsoft YaHei", 11, "bold"))
        self.style.configure("Result.TLabel", font=("Microsoft YaHei", 9))

        # 标题
        ttk.Label(
            root, 
            text="📌 无人机路径规划（分层搜索 | 先直连再中转 | 高效）", 
            style="Title.TLabel"
        ).pack(pady=10)

        # 加载按钮：先创建对象，再pack（修复NoneType错误）
        self.load_btn = ttk.Button(
            root, 
            text="🔍 加载人工确认的路网数据", 
            command=self.load_all_data,
            style="Accent.TButton",
            width=40
        )
        self.load_btn.pack(pady=8)

        # 起点/终点选择框
        self.select_frame = ttk.Frame(root)
        self.select_frame.pack(pady=12, padx=20, fill="x")

        ttk.Label(self.select_frame, text="🟢 起点（主站/中转站/收货站）：", font=("Microsoft YaHei", 10)).grid(row=0, column=0, padx=8, pady=5, sticky="w")
        self.start_combobox = ttk.Combobox(self.select_frame, state="disabled", width=30, font=("Microsoft YaHei", 9))
        self.start_combobox.grid(row=0, column=1, padx=5, pady=5)

        ttk.Label(self.select_frame, text="🔴 终点（主站/中转站/收货站）：", font=("Microsoft YaHei", 10)).grid(row=1, column=0, padx=8, pady=5, sticky="w")
        self.end_combobox = ttk.Combobox(self.select_frame, state="disabled", width=30, font=("Microsoft YaHei", 9))
        self.end_combobox.grid(row=1, column=1, padx=5, pady=5)

        # 规划按钮：先创建对象，再pack（修复NoneType错误）
        self.plan_btn = ttk.Button(
            root, 
            text="📌 规划符合规则的最优路径（分层搜索）", 
            command=self.plan_path,
            state="disabled",
            style="Accent.TButton",
            width=40
        )
        self.plan_btn.pack(pady=8)

        # 结果显示区域
        self.result_frame = ttk.LabelFrame(root, text="📋 路径规划结果（严格遵守规则）")
        self.result_frame.pack(pady=10, padx=20, fill="both", expand=True)
        
        self.result_label = ttk.Label(
            self.result_frame, 
            text="", 
            wraplength=1400, 
            style="Result.TLabel",
            justify="left",
            anchor="w"
        )
        self.result_label.pack(pady=10, padx=10, anchor="w")

    def load_all_data(self):
        """加载节点、禁飞区、链路数据"""
        required_files = ["nodes.csv", "edges_constraint.csv", "no_fly_zones.csv"]
        missing_files = []
        for f in required_files:
            try:
                pd.read_csv(f, encoding='utf-8')
            except:
                missing_files.append(f)
        
        if missing_files:
            messagebox.showerror("文件缺失", f"以下文件未找到：\n{', '.join(missing_files)}")
            return

        # 加载数据
        nodes_ok = self.graph.load_nodes("nodes.csv")
        no_fly_ok = self.graph.load_no_fly_zones("no_fly_zones.csv")
        edges_ok = self.graph.build_edges("edges_constraint.csv")

        if nodes_ok and no_fly_ok and edges_ok:
            self.all_node_names = sorted(self.graph.nodes.keys())
            self.start_combobox["state"] = "readonly"
            self.end_combobox["state"] = "readonly"
            self.plan_btn["state"] = "normal"  # 修复后可正常修改状态
            self.start_combobox["values"] = self.all_node_names
            self.end_combobox["values"] = self.all_node_names
            messagebox.showinfo(
                "加载成功", 
                f"✅ 数据加载完成：\n- 总节点数：{len(self.all_node_names)}个"
            )
        else:
            messagebox.showerror("加载失败", "❌ 数据加载不完整，请检查CSV格式")

    def plan_path(self):
        """执行路径规划并显示结果"""
        start_name = self.start_combobox.get().strip()
        end_name = self.end_combobox.get().strip()

        if not start_name or not end_name:
            messagebox.showwarning("选择为空", "⚠️ 请先选择起点和终点！")
            return
        
        if start_name == end_name:
            self.result_label.config(
                text=f"ℹ️ 起点/终点：{start_name}\n路径：无需规划\n总里程：0.0 km", 
                foreground="blue"
            )
            return

        # 执行分层搜索
        path, total_weight, segment_info = layered_shortest_path(self.graph, start_name, end_name)

        if path:
            # 计算总里程
            total_dist = 0.0
            segment_distances = []
            for i in range(len(path)-1):
                n1 = self.graph.nodes[path[i]]
                n2 = self.graph.nodes[path[i+1]]
                d = round(n1.get_distance(n2), 2)
                total_dist += d
                segment_distances.append(f"{path[i]}({n1.node_type})→{path[i+1]}({n2.node_type}): {d}km")

            # 规则校验状态
            start_type = self.graph.nodes[start_name].node_type
            end_type = self.graph.nodes[end_name].node_type
            has_transfer = len(path) > 2
            
            if start_type == "收貨站" and end_type == "收貨站" and not has_transfer:
                dist_status = "✅ 符合" if total_dist <= 12 else "❌ 超距（直连需≤12km）"
            else:
                dist_status = "✅ 符合（有中转，仅校验单段）"

            # 显示成功结果
            result_text = f"""
✅ 路径规划成功（分层搜索后找到最优路径）！
📌 起点：{start_name}（{start_type}）
📌 终点：{end_name}（{end_type}）
🗺️ 最优路径：{' → '.join(path)}
📏 各段里程：
  {'; '.join(segment_distances)}
📏 各段规则校验：
  {'; '.join(segment_info)}
📊 总里程：{round(total_dist, 2)}km | 规则校验：{dist_status}
📊 总燃料权重：{round(total_weight, 2)} km
💡 路径校验：中转节点均为「主站/中转站」，符合航行规则
            """
            self.result_label.config(text=result_text, foreground="green")
        else:
            # 显示失败结果
            result_text = f"""
❌ 路径规划失败！
📌 起点：{start_name} | 终点：{end_name}
💡 原因：所有可能的路径均违反规则（中转节点是收货站/单段超距/无连通路径）
💡 解决方案：
  1. 检查edges_constraint.csv，补全中转站之间的链路（如瑪麗醫院↔中灣、中灣↔坑口）
  2. 确认中转节点仅为「主站/中转站」
            """
            self.result_label.config(text=result_text, foreground="red")

# ===================== 6. 程序入口 =====================
if __name__ == "__main__":
    root = tk.Tk()
    app = PathPlannerGUI(root)
    root.mainloop()
