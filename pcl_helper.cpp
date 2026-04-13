#include "pcl_helper.h"
#include <glog/logging.h>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <pcl/visualization/pcl_visualizer.h>
#include <thread>
#include <iostream>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/ia_fpcs.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/features/normal_3d.h>         // 法线计算
#include <pcl/features/normal_3d_omp.h>     // 使用OMP需要添加的头文件
#include <pcl/features/fpfh.h>              // FPFH特征
#include <pcl/features/fpfh_omp.h>	
#include <pcl/segmentation/extract_clusters.h>			// 欧式聚类
#include <pcl/features/boundary.h>
#include <pcl/surface/convex_hull.h>
#include <pcl/registration/ia_ransac.h>	                // 采样一致性配准
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>  // NDT头文件
#include <pcl/filters/crop_box.h>   

PclHelper::PclHelper() {}

PclHelper::~PclHelper() {}

bool PclHelper::loadTestPointCloudFromTXT(std::string file_path,pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr) 
{
    std::ifstream file;
	file.open(file_path);
	if (!file.is_open()) {
        LOG(WARNING) << "Could not open any test data file, using synthetic data instead";
        return false;
    }
	LOG(INFO) << "Loading point cloud data from: " << file_path;

    std::string line;
    int line_count = 0;
    int valid_points = 0;

    float x_min = std::numeric_limits<float>::max();
    float x_max = std::numeric_limits<float>::min();
    float y_min = std::numeric_limits<float>::max();
    float y_max = std::numeric_limits<float>::min();
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::min();

    while (std::getline(file, line)) {
        line_count++;
        std::istringstream iss(line);
        float x, y, z;

        if (iss >> x >> y >> z) {
            // TXT文件数据已经是米为单位，直接使用
            pcl::PointXYZ point;
            point.x = x;
            point.y = y;
            point.z = z;
            cloud_ptr->points.push_back(point);
            valid_points++;

            x_min = std::min(x_min, x);
            x_max = std::max(x_max, x);
            y_min = std::min(y_min, y);
            y_max = std::max(y_max, y);
            z_min = std::min(z_min, z);
            z_max = std::max(z_max, z);
        }
    }

    cloud_ptr->width = cloud_ptr->points.size();
    cloud_ptr->height = 1;
    cloud_ptr->is_dense = true;

    file.close();

    // LOG(INFO) << "Loaded " << valid_points << " valid data points from " << file_path;
    // LOG(INFO) << "TXT file reading: No coordinate system conversion applied";
    // LOG(INFO) << "Data units: Already in meters (no unit conversion needed)";
    // LOG(INFO) << "Data range: X[" << std::fixed << std::setprecision(3) << x_min << ", " << x_max
    //           << "], Y[" << y_min << ", " << y_max << "], Z[" << z_min << ", " << z_max
    //           << "] meters";

    return true;
}

bool PclHelper::LoadPLY(const std::string& save_file, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr) {
	if (pcl::io::loadPLYFile<pcl::PointXYZ>(save_file, *cloud_ptr) == -1) {
		PCL_ERROR("Couldn't read file *.ply \n");
		return false;
	}
	return true;
}


bool PclHelper::loadPCD(const std::string &filename,pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr)
{
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(filename, *cloud_ptr) == -1) {

		return false;
	}
	std::vector<int> indices;
	pcl::removeNaNFromPointCloud(*cloud_ptr, *cloud_ptr, indices);
	return true;
}

bool PclHelper::WritePCD(const std::string& save_file, pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr) {
    pcl::io::savePCDFileASCII(save_file, *cloud_ptr);
    return true;
}

// 保存点云到 TXT 文件
void PclHelper::savePointCloudToTxt(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr,const std::string &filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }
	
    for (const auto &point : cloud_ptr->points) {
        file << point.x << " " << point.y << " " << point.z << "\n";
    }

    file.close();
    LOG(INFO) << "Saved point cloud to " << filename << " (" << cloud_ptr->points.size() << " points)\n";
}


// 点选取回调函数
void pointPickingEventOccurred(const pcl::visualization::PointPickingEvent& event, void* viewer_void)
{
	// shift + 点可以输出坐标
	if (event.getPointIndex() == -1)
		return;
	float x, y, z;
	event.getPoint(x, y, z);
	std::cout << "Picked point: (" << x << ", " << y << ", " << z << ")" << std::endl;
}

void PclHelper::cloud_multi_viewer(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_1, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_2) {
	// 点云显示工具
	boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer(new pcl::visualization::PCLVisualizer("Viewer"));
	viewer->getRenderWindow()->GlobalWarningDisplayOff();
	// 注册点选取回调
	viewer->registerPointPickingCallback(pointPickingEventOccurred, (void*)viewer.get());
	// 第一个窗口
	int v1(0);
	viewer->createViewPort(0, 0, 0.5, 1, v1);
	viewer->setBackgroundColor(0, 0, 0, v1);

	// Z轴深度渲染
	pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZ> color_1(cloud_1, "z");
	viewer->addPointCloud<pcl::PointXYZ>(cloud_1, color_1, "cloud_1", v1);

	// 第二个窗口
	int v2(0);
	viewer->createViewPort(0.5, 0, 1, 1, v2);
	viewer->setBackgroundColor(0, 0, 0, v2);
	pcl::visualization::PointCloudColorHandlerGenericField<pcl::PointXYZ> color_2(cloud_2, "z");
	viewer->addPointCloud<pcl::PointXYZ>(cloud_2, color_2, "cloud_2", v2);

	// 添加坐标系
	viewer->addCoordinateSystem(1.0);
	// 显示
	while (!viewer->wasStopped())
	{
		viewer->spinOnce(100);
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
	viewer->close();
}

void PclHelper::cloud_viewer_simple_by_two_color(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr1,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr2)
{
	// 使用共享指针来自动管理、释放指针，避免内存泄露
	pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));		// 可视化
	// 关闭适配警告
	viewer->setWindowName("viewer");
	// 注册点选取回调
	viewer->registerPointPickingCallback(pointPickingEventOccurred, (void*)viewer.get());
	viewer->setBackgroundColor(0, 0, 0);
	// 01 原始点云
	viewer->addPointCloud<pcl::PointXYZ>(cloud_ptr1, "cloud_origin");
	// 颜色渲染：绿色
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 0, 1, 0, "cloud_origin");
	// 02 滤波点云
	viewer->addPointCloud<pcl::PointXYZ>(cloud_ptr2, "cloud_filtered");
	// 颜色渲染：红色
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR, 1, 0, 0, "cloud_filtered");
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud_filtered");
	// 显示
	viewer->addCoordinateSystem(1);	// 坐标轴大小

	while (!viewer->wasStopped()) {
		viewer->spinOnce(100);
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
	viewer->close();	// 手动关闭一下
}


void PclHelper::cloud_viewer_simple(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr) {
	// 创建PCL可视化对象（每次都创建新的）
	pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));		// 可视化
	// 注册点选取回调
	viewer->registerPointPickingCallback(pointPickingEventOccurred, (void*)viewer.get());
	// 设置背景颜色
	viewer->setBackgroundColor(0.05,0.05,0.05,0);
	pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> single_color(cloud_ptr, 0, 255, 0); 	// 颜色渲染
	// 给点云上色
	viewer->addPointCloud<pcl::PointXYZ>(cloud_ptr, single_color, "point_cloud");
	
	// 绘制线
	// viewer->addLine(p4, p8, 1.0, 0.0, 0.0, id + "_line12");
    // // 添加中心点标记
    pcl::PointXYZ center(0, 0, 0);
	// 绘制球体
    viewer->addSphere(center, 0.05, 1, 0.0, 0.0, "center_1");
	// 绘制矩形框
	// viewer->addCube(0.8, 1.2, -0.2, 0.2, -0.18, 0.22, 1.0, 0.0, 0.0, "roi_box");
	
	//////////绘制平面////////////////
	// pcl::ModelCoefficients coeff;
	// coeff.values.resize(4);
	// float scale = 3;
	// coeff.values[0] = 0.00800761;
	// coeff.values[1] = -0.00097302;
	// coeff.values[2] = 0.999967;
	// coeff.values[3] = 0.249491;
	// viewer->addPlane(coeff, "fitted_plane");
	////////////////////////////////
	// 设置点云的大小
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "point_cloud");
	//添加坐标系
	viewer->addCoordinateSystem(1.0);

	// 显示可视化界面
	while (!viewer->wasStopped())
	{
		viewer->spinOnce();
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
	viewer->close();
}

void PclHelper::TransformPointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& transformed_cloud,Eigen::Affine3f transform_2)
{
	pcl::transformPointCloud(*cloud, *transformed_cloud, transform_2);
}

Eigen::Affine3f PclHelper::gen_matrix(){
	Eigen::Affine3f transform_2 = Eigen::Affine3f::Identity();
    // 执行旋转操作 z逆时针30度
    const Eigen::AngleAxis<float> &rotation = Eigen::AngleAxisf(DEG2RAD(30), Eigen::Vector3f::UnitZ());
    transform_2.rotate(rotation);

    // 执行x平移操作
    transform_2.translation() << 1.0, 0, 0;
    std::cout << "transform_2:\n" << transform_2.matrix() << std::endl;
	return transform_2;
}

void PclHelper::PassThrough(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter)
{
	pcl::PassThrough<pcl::PointXYZ> filter_pass;
	filter_pass.setInputCloud(cloud);
	filter_pass.setFilterFieldName("z");
	// 范围Z 0-100
	filter_pass.setFilterLimits(0.0, 100);

	// 深度滤波
	filter_pass.filter(*cloud_filter);
}

void PclHelper::VoxelGrid(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter_voxel)
{
	float s = 0.02;								// 当前单位尺寸的0.01,可以用统计点云密度的方式来设值
	pcl::VoxelGrid<pcl::PointXYZ> filter_voxel;
	filter_voxel.setInputCloud(cloud);			// 设置点云
	filter_voxel.setLeafSize(s, s, s);			// 体素大小
	filter_voxel.filter(*cloud_filter_voxel);	// 执行滤波
}

float PclHelper::CalcDensity(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, float dist_max) {
	std::vector <int> indices(cloud_ptr->size());
	for (int i = 0; i < cloud_ptr->size(); i++){
		indices[i] = i;
	}
	float pointDensity = pcl::getMeanPointDensity<pcl::PointXYZ>(cloud_ptr, indices, dist_max, 8);
	return pointDensity;
}

void PclHelper::FilterRadius(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,double r, int num_min,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_other) {
	pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
	ror.setInputCloud(cloud);			    // 设置输入点云
	ror.setRadiusSearch(r);					// 设置搜索半径
	ror.setMinNeighborsInRadius(num_min);	// 设置最小数量
	// 保留内点
	ror.filter(*cloud_filter);
	// 默认false，保存内点；  true，保存滤掉的外点
	ror.setNegative(true);
	ror.filter(*cloud_other);
}


void PclHelper::FilterStatis(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,int k, double std_v,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_filter,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_other) {
	// 在周围取K个点，在std_v阈值范围内的点要，反向的不要
	pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
	sor.setInputCloud(cloud);		// 设置点云
	sor.setMeanK(k);				// 设置在统计时考虑查询点临近点的数量
	sor.setStddevMulThresh(std_v);	// 判断离群点的阈值（根据需要调整）
	sor.filter(*cloud_filter);		// 滤波
	sor.setNegative(true);
	sor.filter(*cloud_other);
}

void PclHelper::ExtractIndices(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_model,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_out,pcl::PointIndices::Ptr inliers)
{
	pcl::ExtractIndices<pcl::PointXYZ> extract;  // 创建点云提取对象
	extract.setInputCloud(cloud);         // 设置输入点云
	extract.setIndices(inliers);          // 设置分割后的内点为需要提取的点集

	// 模型点云
	extract.setNegative(false);           // false提取内点, true提取外点
	extract.filter(*cloud_model);		  // 提取输出存储到model上

	// 模型外的点
	extract.setNegative(true);
	extract.filter(*cloud_out);			  // 分割出离群点

}

void PclHelper::SegmentPlane(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointIndices::Ptr inliers,pcl::ModelCoefficients::Ptr coefficients)
{
	// 分割平面
	pcl::SACSegmentation<pcl::PointXYZ> seg;
	seg.setOptimizeCoefficients(true);      // 可选择配置，设置模型系数需要优化
	seg.setMethodType(pcl::SAC_RANSAC);		// 设置分割方法
	seg.setMaxIterations(2000);				// 最大迭代次数，不设置的话默认迭代50次
	seg.setDistanceThreshold(2);
	seg.setModelType(pcl::SACMODEL_PLANE);
	seg.setInputCloud(cloud);			  // 设置输入系数
	seg.segment(*inliers, *coefficients); // 执行点云分割

}

void PclHelper::SegmentGround(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,Eigen::Vector4f& plane_model,float& delta_pitch,float& delta_roll, float& delta_height)
{
	// 分割地面
	pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
	pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients());

	pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.02f);  // e.g. 0.02m
    seg.setAxis(Eigen::Vector3f::UnitZ());
    seg.setEpsAngle(20.0f * M_PI / 180.0f);  // Allow 20 degrees tilt
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);


	// Plane equation: ax + by + cz + d = 0
    float a = coefficients->values[0];
    float b = coefficients->values[1];
    float c = coefficients->values[2];
    float d = coefficients->values[3];

	// Ensure normal points up (z component positive)
    if (c < 0) {
        a = -a;
        b = -b;
        c = -c;
        d = -d;
    }

	delta_pitch = std::atan2(-a, c);
    // Roll (rotation around X): tan(roll) = b/c
    delta_roll = std::atan2(b, c);
    // Height (distance from origin to plane along Z): z = -d/c
    delta_height = -d / c;

	plane_model[0] = a;
	plane_model[1] = b;
	plane_model[2] = c;
	plane_model[3] = d;
}


void PclHelper::CalcNormals(pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud, pcl::PointCloud<pcl::Normal>::Ptr &normals_ptr, double R) {
    pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> n; // OMP加速
    n.setInputCloud(cloud);                          // 设置输入点云
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
    n.setSearchMethod(tree);                         // 设置近邻搜索算法
    n.setNumberOfThreads(8);                         // 设置openMP的线程数
    n.setRadiusSearch(R);                            // 设置搜索半径
    n.compute(*normals_ptr);                         // 计算表面法线特征
}

void PclHelper::CalcFPFH(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, pcl::PointCloud<pcl::Normal>::Ptr& normals_ptr, pcl::PointCloud<pcl::FPFHSignature33>::Ptr &fpfh_ptr, double R) {
    pcl::FPFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33> f;
    f.setInputCloud(cloud_ptr);        // 计算输入点云
    f.setInputNormals(normals_ptr);    // 计算法向量      
    // 设置近邻搜索算法
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree2(new pcl::search::KdTree<pcl::PointXYZ>());
    f.setSearchMethod(tree2);               
    // 注意：此处使用的半径必须要大于估计表面法线时使用的半径!!!
    f.setRadiusSearch(R * 1.5);        // 设置半径
    f.compute(*fpfh_ptr);              // 计算fpfh特征值
}


void PclHelper::EucCluster(float d_min, pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_ptr, std::vector<pcl::PointIndices> &cluster_indices_ptr, int num_min) {
	int num_max = int(cloud_ptr->size() / 2);	// 最大数量
	// 搜索方法
	pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree <pcl::PointXYZ>);
	tree->setInputCloud(cloud_ptr);
	pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
	ec.setClusterTolerance(d_min);			// 两点距离小于此值则认为属于同一簇
	ec.setMinClusterSize(num_min);		    // 簇的最小数量	
	ec.setMaxClusterSize(num_max);		    // 簇的最大数量
	ec.setSearchMethod(tree);			    // 设置搜索方法
	ec.setInputCloud(cloud_ptr);		    // 设置输入点云
	ec.extract(cluster_indices_ptr);		// 执行分割
}


void PclHelper::ClusterViewerByIndex(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_plane_ptr, pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, std::vector<pcl::PointIndices>& cluster_indices_ptr) {
	boost::shared_ptr<pcl::visualization::PCLVisualizer>viewer(new pcl::visualization::PCLVisualizer("Cluster")); ;
	viewer->getRenderWindow()->GlobalWarningDisplayOff();
	viewer->setBackgroundColor(0, 0, 0);
	viewer->setWindowName(u8"欧式聚类");
	int begin = 0;
	for (auto it = cluster_indices_ptr.begin(); it != cluster_indices_ptr.end(); ++it)
	{
		pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cluster(new pcl::PointCloud<pcl::PointXYZ>);
		for (auto pit = it->indices.begin(); pit != it->indices.end(); pit++)
		{
			cloud_cluster->push_back(cloud_ptr->points[*pit]);
		}
		std::stringstream ss;
		ss  << "./Euclidean_cluster_" << begin + 1 << ".pcd";
		pcl::io::savePCDFileBinary(ss.str(), *cloud_cluster);
		cout << ss.str() << "保存完毕！！！" << endl;

		begin++;

		// 可视化相关的代码（速记颜色）
		uint8_t R = rand() % (256) + 0;
		uint8_t G = rand() % (256) + 0;
		uint8_t B = rand() % (256) + 0;
		std::string str;
		ss >> str;
		pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> color(cloud_cluster, R, G, B);
		viewer->addPointCloud<pcl::PointXYZ>(cloud_cluster, color, str);
		viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, str);
	}
	// 地面点云
	pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> color_plane(cloud_plane_ptr, 255, 0, 0); 	// R
	//viewer->addPointCloud<pcl::PointXYZ>(cloud_plane_ptr, color_plane, "plane");

	while (!viewer->wasStopped())
	{
		viewer->spinOnce(100);
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
	viewer->close();
}

void PclHelper::CalcBoundary(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_ptr, pcl::PointCloud<pcl::Normal>::Ptr& normals_ptr,pcl::PointCloud<pcl::Boundary>::Ptr& bound_ptr) 
{
	// 估计边界器
	pcl::BoundaryEstimation<pcl::PointXYZ, pcl::Normal, pcl::Boundary> be;
	pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);					// 搜索方法

	be.setInputCloud(cloud_ptr);		// 设置点云
	be.setInputNormals(normals_ptr);	// 法向量
	be.setSearchMethod(tree);			// 设置搜索方法
	be.setKSearch(30);					// 设置K近邻，适应稠密点云
	be.setAngleThreshold(M_PI * 0.5);   // 角度阈值，大于该值为边界点
	be.compute(*bound_ptr);
	int bound_count = 0;
	for (int i = 0; i < bound_ptr->size(); i++){
		if (bound_ptr->points[i].boundary_point != 0){
			bound_count++;
		}
	}
	cout << "边界点的数量:" << bound_count << endl;
}

void PclHelper::ConvexHull(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_hull,std::vector<pcl::Vertices> &polygons)
{
	pcl::ConvexHull<pcl::PointXYZ> hull;				// 凸包对象
	hull.setInputCloud(cloud);					// 设置输入点云
	hull.setDimension(3);						// 设置输入点云的维度（2d or 3d）
	hull.setComputeAreaVolume(true);			// 设置为ture，则会计算凸包的总面积和体积
	hull.reconstruct(*cloud_hull, polygons); 	// 开始计算（最后调用）

	float area = hull.getTotalArea();			// 面积
	float volume = hull.getTotalVolume();		// 体积
	cout << "凸包的面积:" << area / pow(10., 2) << " cm2" << endl;
	cout << "凸包的体积:" << volume / pow(10., 3) << " cm3" << endl;
}

void PclHelper::SacAlign(
    pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_source_ptr,				// 原始关键点
    pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_target_ptr,				// 目标关键点
    pcl::PointCloud<pcl::FPFHSignature33>::Ptr& fpfh_source_ptr,	// 原始特征
    pcl::PointCloud<pcl::FPFHSignature33>::Ptr& fpfh_target_ptr,    // 目标特征
    pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_fpfh_ptr)
	{              // FPFH变换
	float dist_max = 2;
	int num_ori = cloud_source_ptr->points.size();
    std::vector<int> indices(num_ori);
	for (int i = 0; i < num_ori; i++){
        indices[i] = i;
    }
	double pointDensity = pcl::getMeanPointDensity<pcl::PointXYZ>(cloud_source_ptr, indices, dist_max, 8);
    pcl::SampleConsensusInitialAlignment<pcl::PointXYZ, pcl::PointXYZ, pcl::FPFHSignature33> scia;
    scia.setInputSource(cloud_source_ptr);		    // 设置原始的关键点
    scia.setInputTarget(cloud_target_ptr);		    // 设置目标的关键点
    scia.setSourceFeatures(fpfh_source_ptr);	    // 原始关键点的特征
    scia.setTargetFeatures(fpfh_target_ptr);        // 目标关键点的特征
    scia.setMinSampleDistance(pointDensity * 6);	// 设置采样点之间的最小距离，满足的被当做采样点
    scia.setNumberOfSamples(100);			        // 设置每次采样的数量（增加配准精度）
    scia.setCorrespondenceRandomness(6);	        // 随机特征点对应的数量

    // 粗配准的结果
    scia.align(*cloud_fpfh_ptr);

    // 粗配准结果：稠密点云旋转
    Eigen::Matrix4d RT_fpfh = scia.getFinalTransformation().cast<double>();

    // 点云变换
    pcl::transformPointCloud(*cloud_source_ptr, *cloud_fpfh_ptr, RT_fpfh);
}

void PclHelper::IcpAlign(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_source_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_target_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_output_ptr) 
{
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> ICP;
    ICP.setInputSource(cloud_source_ptr);           // 设置原始点云
    ICP.setInputTarget(cloud_target_ptr);           // 设置目标点云
    ICP.setMaximumIterations(150);			        // 设置最大迭代次数
    ICP.align(*cloud_output_ptr);                   // 对其
   // Eigen::Matrix4d RT_icp = ICP.getFinalTransformation().cast<double>();  // 最终矩阵
}

void PclHelper::NdtAlign(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_source_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_target_ptr,pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_output_ptr) {
    pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
    ndt.setInputSource(cloud_source_ptr);
    ndt.setInputTarget(cloud_target_ptr);

    ndt.setStepSize(10);                    // 为More-Thuente线搜索设置最大步长
    ndt.setResolution(0.01);                // 设置NDT网格结构的分辨率（VoxelGridCovariance）
    ndt.setMaximumIterations(100);           // 设置匹配迭代的最大次数
    //ndt.setTransformationEpsilon(pointDensity);    // 为终止条件设置最小转换差异
    ndt.align(*cloud_output_ptr);
    cout << "是否收敛:" << ndt.hasConverged() << endl;
    cout << "收敛分数:" << ndt.getFitnessScore() << endl;
    cout << "变换矩阵\n" << ndt.getFinalTransformation() << endl;
}


void PclHelper::CreateLine(float cx,float cy,float cz,float length,float width,float height,pcl::PointXYZ &pt1,pcl::PointXYZ &pt2,pcl::PointXYZ &pt3,pcl::PointXYZ &pt4,pcl::PointXYZ &pt5,pcl::PointXYZ& pt6,pcl::PointXYZ& pt7,pcl::PointXYZ& pt8)
{
	    // 计算立方体的8个顶点
    float half_length = length / 2.0;
    float half_width = width / 2.0;
    float half_height = height / 2.0;

    pt1 = pcl::PointXYZ(cx - half_length, cy - half_width, cz - half_height);
    pt2 = pcl::PointXYZ(cx + half_length, cy - half_width, cz - half_height);
    pt3 = pcl::PointXYZ(cx + half_length, cy + half_width, cz - half_height);
    pt4 = pcl::PointXYZ(cx - half_length, cy + half_width, cz - half_height);
    pt5 = pcl::PointXYZ(cx - half_length, cy - half_width, cz + half_height);
    pt6 = pcl::PointXYZ(cx + half_length, cy - half_width, cz + half_height);
    pt7 = pcl::PointXYZ(cx + half_length, cy + half_width, cz + half_height);
    pt8 = pcl::PointXYZ(cx - half_length, cy + half_width, cz + half_height);
}


// ROI裁剪函数 - 保留ROI区域内的点，去除ROI外的点
void PclHelper::crop_domain(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& output_cloud,float cx, float cy, float cz,float length, float width, float height)
{
    // 计算边界框的最小点和最大点
    float half_length = length / 2.0;
    float half_width = width / 2.0;
    float half_height = height / 2.0;
    
    Eigen::Vector4f min_point(cx - half_length, cy - half_width, cz - half_height, 1.0);
    Eigen::Vector4f max_point(cx + half_length, cy + half_width, cz + half_height, 1.0);
    
	// cloud_viewer_simple(input_cloud);
    // 使用CropBox滤波器
    pcl::CropBox<pcl::PointXYZ> crop_box_filter;
    crop_box_filter.setInputCloud(input_cloud);
    crop_box_filter.setMin(min_point);
    crop_box_filter.setMax(max_point);
	//是否反转
	crop_box_filter.setNegative(false);
    crop_box_filter.filter(*output_cloud);
}

void PclHelper::crop_domain_by_axis(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,pcl::PointCloud<pcl::PointXYZ>::Ptr& output_cloud,float min_height,float max_height,std::string axis)
{
	pcl::PassThrough<pcl::PointXYZ> pass;
	pass.setInputCloud(input_cloud);
    pass.setFilterFieldName(axis);
    pass.setFilterLimits(min_height, max_height);
    pass.filter(*output_cloud);
}

void PclHelper::area_center(pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud,Eigen::Vector4f& centroid)
{
	pcl::compute3DCentroid(*input_cloud, centroid);
	LOG(INFO) << "Filtered cloud centroid: (" << centroid[0] << ", " << centroid[1] << ", " << centroid[2] << ")";
}
    