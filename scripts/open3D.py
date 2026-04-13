# https://www.open3d.org/docs/release/tutorial/

import open3d as o3d
import numpy as np
import copy

class Open3D:
    def __init__(self):
        pass

    def gen_point_cloud_by_point(self):
        points = np.array([[0,0,0],
                           [1,0,0],
                           [0,1,0],
                           [1,1,0]])
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        return pcd


    def read_point_cloud_by_txt(self,path):
        points = np.loadtxt(path)
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        return pcd
    
    def write_point_cloud_by_txt(self,pcd,path):
        points = np.asarray(pcd.points)
        np.savetxt(path, points, fmt='%.3f')

    def read_point_cloud_by_pcd_or_ply(self,path):
        pcd = o3d.io.read_point_cloud(path)
        return pcd
    
    def write_point_cloud_by_pcd(self,path,pcd):
        o3d.io.write_point_cloud(path,pcd)

    def show_point_cloud(self,pcd):
        o3d.visualization.draw(pcd)

    def CalcNormals(self,pcd):
        # 计算法线，搜索半径0.01m,只考虑领域内的30个点
        pcd.estimate_normals(search_param = o3d.geometry.KDTreeSearchParamHybrid(radius = 0.01,max_nn = 30))
        return pcd


    def show_point_cloud_simple(self,pcd):
        # R 键 恢复点云视角
        # N 键 可以选择是否显示法向量
        # + - 调节点的大小
        # 滚轮代表放大
        # pcd.paint_uniform_color([1,0,1])   # 设置点云颜色
        # pcd = self.CalcNormals(pcd)      # 如果需要显示法线，需要先计算法线
        coord_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5, origin=[0,0,0])
        pcd.append(coord_frame)
        o3d.visualization.draw_geometries(pcd,
                                          window_name = "Open3D",
                                          width=1920,height=1080,
                                          left = 50,top = 50,
                                          point_show_normal = False)  # 是否显示法向量
        
    def show_point_cloud_by_custom(self,pcd):
        # 自定义显示点云
        viewer = o3d.visualization.Visualizer()
        viewer.create_window(window_name = "可视化",width = 800,height = 600)
        # 界面参数选项
        opt = viewer.get_render_option()
        # 背景颜色
        opt.background_color = np.asarray([1,1,1])
        # 点大小
        opt.point_size =1
        # 添加坐标系
        opt.show_coordinate_frame = True
        # 颜色
        pcd.paint_uniform_color([1,0,1])
        viewer.add_geometry(pcd)

        # 激活界面循环
        viewer.run()
        viewer.destroy_window()

    def translate_point_cloud(self,pcd,x,y,z):
        pcd_x = copy.deepcopy(pcd).translate((x,y,z))
        return pcd_x
    
    def rotate_point_cloud(self,pcd,angle_x,angle_y,angle_z):
        pcd_r = copy.deepcopy(pcd)
        
        # 绕XYZ旋转的角度
        R = o3d.geometry.get_rotation_matrix_from_xyz((np.deg2rad(angle_x), np.deg2rad(angle_y), np.deg2rad(angle_z)))
        pcd_r.rotate(R, center=(0,0,0))
        return pcd_r

    def num_of_point(self,pcd):
        points = np.array(pcd.points)
        pointNum = points.shape[0]
        pointNum = len(pcd.points)
        return pointNum


    def Octree(self,pcd):
        # 可以查看Octree
        octree = o3d.geometry.Octree(max_depth = 10)  # 设置最大深度
        octree.convert_from_point_cloud(pcd,size_expand = 0.1) # 叶子节点的大小
        return octree
    
    def KDtree(self,pcd):
        # 建立原始数据点云的k-d树结构
        k_dTree = o3d.geometry.KDTreeFlann(pcd)
        dist_max = 0.1
        ptsIdx = []
        points = np.array(pcd.points)
        pointNum = points.shape[0]
        for i in range(0,pointNum):
            [k, idx, dist] = k_dTree.search_knn_vector_3d(pcd.points[i],k)
            if dist[0] < dist_max:
                ptsIdx.append(i)

        same_part = pcd.select_by_index(ptsIdx)  # 如果需要反向pcd.select_by_index(ptsIdx,invert = True)
        return same_part
    
    def CalcDensity(self,pcd):
    # 计算点云密度大小:遍历点云，计算最近点的距离并累加平均和
        pass

    # 常见去噪算法
    # 1、统计滤波
    def FilterStatis(self,pcd):
        # 当判断点的k近邻平均距离大于[平均距离+u*A],即判定为噪声点
        pc,idx = pcd.remove_statistical_outlier(k,u)


    # 2、半径滤波
    def FilterRadius(self,pcd):
        # 对于点云中任意一点，设其半径R内有K个点，当K< MinPts时，即可识别该点为噪声点。
        pc,idx = pcd.remove_radius_outlier(MinPts,R)


    def VoxelGrid(self,pcd): # 体素滤波
        # 每个占用的体素通过平均内部所有点生成一个点
        pcd = pcd.voxel_down_sample(voxel_size = 0.01)
        return pcd
    
    def comput_point_cloud_distance(self,pcd1,pcd2):
        # 计算点云之间的距离，就是遍历一个点云，算一个点到另外一片点云的最近距离
        dist = pcd2.compute_point_cloud_distance(pcd1)
        idx = [i for i,distance in enumerate(dist) if distance > 0.5]
        same_part = pcd2.select_by_index(idx)

    def AABB(self,pcd):
        # 获取AABB包围盒
        aabb = pcd.get_axis_aligned_bounding_box()
        # 设置颜色
        aabb.color = (1,0,0)
        # 包围盒的中心坐标
        [center_x,center_y,center_z] = aabb.get_center()
        # 包围盒8个顶点坐标
        vertices = aabb.get_box_points()
        # 包围盒的所有边
        side = aabb.get_extent()
        return aabb


    def OBB(self,pcd):
        # 获取OBB包围盒
        obb = pcd.get_oriented_bounding_box()
        # 设置颜色
        obb.color = (0,0,1)
        # 包围盒中心坐标
        [center_x,center_y,center_z] = obb.get_center()
        # 包围盒顶点坐标
        vertices = obb.get_box_points()
        return obb
    
    def area_center(self,pcd):
        center = pcd.get_center()
        return center
    
    def ransac(self,pcd):
        # 平面分割：随机采样一致性，使用ransac方法在点云中分割出平面
        # 算法步骤:
        # 1、确定拟合模型
        # 2、确定拟合该模型每次需要的点个数
        # 3、随机选点计算模型参数
        # 4、根据距离d计算inlier个数
        # 5、重复随机，保留inlier个数最多的那个模型
        plane_model, inliers = pcd.segment_plane(0.01,3,1000) # [距离阈值，选择点个数，迭代次数]
        [a,b,c,d] = plane_model
        print(f"Plane equation:{a:.2f}x+{b:.2f}y+{c:.2f}z+{d:.2f} = 0")

        # 内点
        inlier_cloud = pcd.select_by_index(inliers)

        # 外点
        outlier_cloud = pcd.select_by_index(inliers,invert = True)

        return inlier_cloud,outlier_cloud
    

    def DBSCAN(self,pcd):
        # 聚类分割
        labels = np.array(pcd.cluster_dbscam(eps=0.4,min_points=5))


    def pass_through_filter_bbox(self,pcd, axis='z', min_val=-1.0, max_val=1.0):
        """
        使用边界框实现直通滤波
        axis: 'x', 'y', 'z' 或组合 ['x', 'y', 'z']
        min_val/max_val: 可以是单个值或对应每个轴的列表
        """
        # 获取点云边界
        bbox = pcd.get_axis_aligned_bounding_box()
        min_bound = bbox.min_bound
        max_bound = bbox.max_bound
        
        # 设置裁剪范围
        if isinstance(axis, str):
            axis = [axis]
        
        if isinstance(min_val, (int, float)):
            min_val = [min_val] * len(axis)
        if isinstance(max_val, (int, float)):
            max_val = [max_val] * len(axis)
        
        # 创建新的边界
        new_min = min_bound.copy()
        new_max = max_bound.copy()
        
        axis_map = {'x': 0, 'y': 1, 'z': 2}
        for ax, mn, mx in zip(axis, min_val, max_val):
            idx = axis_map[ax]
            new_min[idx] = max(min_bound[idx], mn)
            new_max[idx] = min(max_bound[idx], mx)
        
        # 创建裁剪框
        crop_box = o3d.geometry.AxisAlignedBoundingBox(min_bound=new_min, max_bound=new_max)
        
        # 执行裁剪
        filtered_pcd = pcd.crop(crop_box)
        
        return filtered_pcd



if __name__ == "__main__":
    O3d = Open3D()
    pcd = O3d.read_point_cloud_by_txt("/home/standard/下载/10.10.71.121/202601191547/2026-1-15-15-38-29.14.depth_camera_origin.txt")
    # pcd = O3d.gen_point_cloud_by_point()
    pcd_x = O3d.rotate_point_cloud(pcd,0,-17.5138,0)
    pcd_x.paint_uniform_color([1,0,0])
    O3d.show_point_cloud_simple([pcd,pcd_x])
    O3d.write_point_cloud_by_txt(pcd_x,'./output.txt')
    

