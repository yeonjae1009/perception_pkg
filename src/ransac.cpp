#include <ros/ros.h>
#include <string>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>


class PointCloudProcessor {
public:
    PointCloudProcessor()
        : nh_("~")
    {
        nh_.param("z_threshold", z_threshold_, 0.1f);
        nh_.param("topic_input", topic_input_, std::string("/roi/roi"));
        nh_.param("topic_output", topic_output_, std::string("ransac_output"));

        sub_ = nh_.subscribe(topic_input_, 1, &PointCloudProcessor::cloudCallback, this);
        pub_output_ = nh_.advertise<sensor_msgs::PointCloud2>(topic_output_, 1);

        ROS_INFO("PointCloudProcessor initialized with z_threshold: %f", z_threshold_);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher pub_output_;
    float z_threshold_;
    std::string topic_input_, topic_output_;

    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input) {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        std::cout << "ransac" << std::endl;
        pcl::fromROSMsg(*input, cloud);

        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

        pcl::SACSegmentation<pcl::PointXYZ> seg;
        seg.setOptimizeCoefficients(true);
        // 방향에 상관없이 수직으로 서있는 모든 벽을 제거하고 싶을때(해봤는데 안됨)
        // seg.setModelType(pcl::SACMODEL_PARALLEL_PLANE);
        seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setAxis(Eigen::Vector3f(0, 0, 1.0));
        seg.setEpsAngle(0.45);
        seg.setDistanceThreshold(z_threshold_);
        seg.setMaxIterations(1000);
        seg.setInputCloud(cloud.makeShared());
        seg.segment(*inliers, *coefficients);
        if (inliers->indices.empty()) {
            ROS_ERROR("Could not estimate a planar model for the given dataset.");
            return;
        }

        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(cloud.makeShared());
        extract.setIndices(inliers);
        extract.setNegative(true);
        pcl::PointCloud<pcl::PointXYZ> non_ground_cloud;
        extract.filter(non_ground_cloud);

        sensor_msgs::PointCloud2 output;
        pcl::toROSMsg(non_ground_cloud, output);
        output.header.frame_id = input->header.frame_id;
        pub_output_.publish(output);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "point_cloud_processor");
    PointCloudProcessor processor;
    ros::spin();
    return 0;
}