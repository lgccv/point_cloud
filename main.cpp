// # include <iostream>
// # include "pcl_helper.h"
// # include <pcl/point_types.h>
// # include <pcl/io/ply_io.h>
// # include <glog/logging.h>
// # include <memory>
// # include <pcl/visualization/pcl_visualizer.h>
// # include <pcl/common/transforms.h>

// pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);  // 存放XYZ点云
// pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZ>);

// int main(){
// 	std::shared_ptr<PclHelper> pcl_helper = std::make_shared<PclHelper>();

//     std::string pcd_file = "/home/standard/code/pcl/data/bunny.pcd";
//     pcl_helper->loadPCD(pcd_file,cloud);

//     pcl_helper->VoxelGrid(cloud,transformed_cloud);

//     pcl_helper -> cloud_multi_viewer(cloud,transformed_cloud);

//     return 0;
// }
// 报错解决：https://blog.csdn.net/weixin_45661482/article/details/125787713

#include <iostream>
#include <string.h>
#include <pcl/io/pcd_io.h>		
#include <pcl/point_cloud.h>			
#include <pcl/point_types.h>

#include <pcl/filters/voxel_grid.h>				// 体素下采样
#include <pcl/filters/extract_indices.h>		// 索引滤波

#include <pcl/sample_consensus/method_types.h>	// 采样一致性：方法类型
#include <pcl/sample_consensus/model_types.h>	// 采样一致性：模型类型
#include <pcl/ModelCoefficients.h>				// 模型系数
#include <pcl/segmentation/sac_segmentation.h>	// 语义分割

#include <pcl/visualization/cloud_viewer.h>	    // 点云显示


using namespace std;
typedef pcl::PointXYZ PointT;


// 存储数据
pcl::PointCloud<PointT>::Ptr cloud_ori(new pcl::PointCloud<PointT>),	// 原始点云
cloud(new pcl::PointCloud<PointT>),		// 滤波点云
cloud_p(new pcl::PointCloud<PointT>),
cloud_n(new pcl::PointCloud<PointT>);


int main() {

	// 01 读取点云
	string file = "/home/standard/code/pcl/data/table_scene_lms400.pcd";
	if (pcl::io::loadPCDFile(file, *cloud_ori)) {
		PCL_ERROR("Couldn't read file *.pcd \n");
		return (-1);
	}

	// 02 体素降采样，提升处理速度
	pcl::VoxelGrid<PointT> sor_voxel;
	float s = 0.01;
	sor_voxel.setInputCloud(cloud_ori);
	sor_voxel.setLeafSize(s, s, s);
	sor_voxel.filter(*cloud);

	// 03 语义分割
	pcl::SACSegmentation<PointT> seg;		// 语义分割器
	seg.setOptimizeCoefficients(true);		// 对模型参数是否进行优化
	seg.setModelType(pcl::SACMODEL_PLANE);	// 设置拟合模型：平面
	seg.setMethodType(pcl::SAC_RANSAC);		// 设置分割方法：采样一致性
	seg.setMaxIterations(1000);				// 设置最大迭代次数
	seg.setDistanceThreshold(0.01);			// 设置判断为模型内点的数量

	// 04 分割滤波

	// 当点云数量大于30%，循环执行语义分割任务
	pcl::PointIndices::Ptr indexs(new pcl::PointIndices());				// 点云索引
	pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients());	// 模型系数
	pcl::ExtractIndices<PointT> extract; // 索引滤波

	boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer(new pcl::visualization::PCLVisualizer("Viewer"));
	// 关闭警告
	viewer->getRenderWindow()->GlobalWarningDisplayOff();
	// 窗口1
	int v1(0);
	viewer->createViewPort(0, 0, 0.5, 1, v1);
	viewer->setBackgroundColor(0, 0, 0, v1);
	// 窗口2
	int v2(0);
	viewer->createViewPort(0.5, 0, 1, 1, v2);
	viewer->setBackgroundColor(0, 0, 0, v2);

	int i = 0;
	int point_num = cloud->points.size();
	while (!viewer->wasStopped())
	{
		if (int(cloud->points.size()) < 0.3 * point_num)
		{
			viewer->spinOnce(100);
			break;
		}
		// 设置输入点云
		seg.setInputCloud(cloud);
		// 执行语义分割
		seg.segment(*indexs, *coeffs);
		if (indexs->indices.size() == 0)
		{
			cerr << "没有估计出模型" << endl;
			break;
		}

		// 索引滤波：分离出单独点云（面）
		extract.setInputCloud(cloud);
		extract.setIndices(indexs);
		extract.setNegative(false);
		extract.filter(*cloud_p);
		// 剩余点云
		extract.setNegative(true);
		extract.filter(*cloud_n);

		i += 1;
		cout << "迭代次数: " << i << endl;

		// 显示点云
		pcl::visualization::PointCloudColorHandlerGenericField<PointT> color_p(cloud_p, "z");
		pcl::visualization::PointCloudColorHandlerGenericField<PointT> color_n(cloud_n, "z");
		if (i == 1){
			viewer->addPointCloud<PointT>(cloud_p, color_p, "plane", v1);
			viewer->addPointCloud<PointT>(cloud_n, color_n, "points", v2);
			viewer->addText("idx=" + to_string(i), 10, 10, "plane");
		}
		else{
			viewer->updatePointCloud<PointT>(cloud_p, color_p, "plane");
			viewer->updatePointCloud<PointT>(cloud_n, color_n, "points");
			viewer->updateText("idx=" + to_string(i), 10, 10, "plane");
		}

		// 等3秒钟后更新
		viewer->spinOnce(3000);
		cloud.swap(cloud_n);
	}
	cout << "程序结束" << endl;
	viewer->close();
	system("pause");
	return 0;

	// pcl::visualization::PCLVisualizer viewer("Viewer");
	// viewer.setBackgroundColor(0, 0, 0);
	// viewer.addPointCloud<PointT>(cloud_p, "plane");
	// viewer.addPointCloud<PointT>(cloud_n, "points");
	// viewer.addText("idx=" + to_string(i), 10, 10, "plane");
	// viewer.spin();
	// return 0;

	// pcl::visualization::CloudViewer viewer("Viewer");
	return 0;
}