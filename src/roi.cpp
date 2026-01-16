#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int32.h>
#include <nav_msgs/Odometry.h>
// #include <autocarz/WaypointInfo.h>

#include <string>
#include <fstream>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

#define MAX_BUFF 300
#define WORDS_PER_LINE 5

class PointCloudProcessor {
public:
    PointCloudProcessor()
        : nh_("~")
    {
        nh_.param("path_in", globalPathFileIn_, std::string(""));
        nh_.param("path_out", globalPathFileOut_, std::string(""));
        nh_.param("pointcloud_topic", pcTopic_, std::string(""));
        nh_.param("roi_idxlen", roiNum_, 0);
        nh_.param("roi_idx_start", roiNumStart_, 0);
        nh_.param("is_livox", isLivox_, false);
        nh_.param("radius_dim", radiusDim_, 0.0);
        nh_.param("interval", interval_, 6);

        zThreshold_ = isLivox_ ? 0.4 : 0.2;

        readPathIn(globalPathFileIn_);
        readPathOut(globalPathFileOut_);

        pcSub_ = nh_.subscribe(pcTopic_, 1, &PointCloudProcessor::pointCloudCallback, this);
        
        odomSub_ = nh_.subscribe("/odom", 1, &PointCloudProcessor::odomCallback, this);
        // waypointInfoSub_ = nh_.subscribe("/waypointInfo", 1, &PointCloudProcessor::waypointInfoCallback, this);
        InwaypointInfoSub_ = nh_.subscribe("/curWaypointIdxIn", 1, &PointCloudProcessor::InwaypointInfoCallback, this);
        OutwaypointInfoSub_ = nh_.subscribe("/curWaypointIdxOut", 1, &PointCloudProcessor::OutwaypointInfoCallback, this);


        clusterPub_ = nh_.advertise<sensor_msgs::PointCloud2>("roi", 1);
        voxelPub_ = nh_.advertise<sensor_msgs::PointCloud2>("voxel_grid", 1);
        if (isLivox_) maxRoiPub_ = nh_.advertise<std_msgs::Float32>("max_roi_dis_in", 1);
    }
private:
    ros::NodeHandle nh_;
    ros::Subscriber pcSub_, odomSub_, InwaypointInfoSub_, OutwaypointInfoSub_;
    ros::Publisher clusterPub_, maxRoiPub_, voxelPub_;
    std::string globalPathFileIn_, globalPathFileOut_, pcTopic_;
    int roiNum_, roiNumStart_, interval_;
    bool isLivox_;
    float zThreshold_;
    double radiusDim_;
    std::vector<float> globalInPathX_, globalInPathY_, globalInPathRadius_, globalOutPathX_, globalOutPathY_, globalOutPathRadius_;
    bool checkReadPath_ = false, checkOdom_ = false, IncheckCurWaypointIndx_ = false, OutcheckCurWaypointIndx_ = false;
    float maxRoiX_ = 0;
    int wayIndx_[MAX_BUFF] = {0};
    float htMat_[12] = {0};

    void readPathIn(const std::string& globalPathFile)
    {
        std::ifstream fin(globalPathFile);
        if (!fin.is_open()) {
            ROS_ERROR("Could not open the file: %s", globalPathFile.c_str());
            return;
        }

        float value;
        int indx = 0;
        while (fin >> value)
        {
            if (indx % WORDS_PER_LINE == 0) globalInPathX_.push_back(value);
            else if (indx % WORDS_PER_LINE == 1) globalInPathY_.push_back(value);
            else if (indx % WORDS_PER_LINE == 3) globalInPathRadius_.push_back(value);
            indx++;
        }
        if (indx / WORDS_PER_LINE != globalInPathX_.size()) {
            ROS_WARN("Path lines: %lu did not match globalNum: %lu", globalInPathX_.size(), indx / WORDS_PER_LINE);
        }
        checkReadPath_ = true;
    }

    void readPathOut(const std::string& globalPathFile)
    {
        std::ifstream fin(globalPathFile);
        if (!fin.is_open()) {
            ROS_ERROR("Could not open the file: %s", globalPathFile.c_str());
            return;
        }

        float value;
        int indx = 0;
        while (fin >> value)
        {
            if (indx % WORDS_PER_LINE == 0) globalOutPathX_.push_back(value);
            else if (indx % WORDS_PER_LINE == 1) globalOutPathY_.push_back(value);
            else if (indx % WORDS_PER_LINE == 3) globalOutPathRadius_.push_back(value);
            indx++;
        }
        if (indx / WORDS_PER_LINE != globalOutPathX_.size()) {
            ROS_WARN("Path lines: %lu did not match globalNum: %lu", globalOutPathX_.size(), indx / WORDS_PER_LINE);
        }
        checkReadPath_ = true;
    }

    void pointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& inputPclRaw)
    {
        if (checkReadPath_ && (IncheckCurWaypointIndx_ || OutcheckCurWaypointIndx_))
        {
            // std::cout << "roi" << std::endl;
            pcl::PointCloud<pcl::PointXYZI> inputCloud, voxelCloud, roiCloud;
            pcl::fromROSMsg(*inputPclRaw, inputCloud);

            // ROS_INFO("Point count before voxelization: %lu", inputCloud.size());

            pcl::VoxelGrid<pcl::PointXYZI> voxelFilter;
            voxelFilter.setInputCloud(inputCloud.makeShared());
            voxelFilter.setLeafSize(0.1f, 0.1f, 0.1f);
            voxelFilter.filter(voxelCloud);

            sensor_msgs::PointCloud2 voxelOutput;
            pcl::toROSMsg(voxelCloud, voxelOutput);
            voxelOutput.header.frame_id = "base_link";
            voxelPub_.publish(voxelOutput);

            // ROS_INFO("Point count after voxelization: %lu", voxelCloud.size());

            // std::cout<< IncheckCurWaypointIndx_ << std:: endl;
            if (IncheckCurWaypointIndx_) {
                processPointCloudIn(voxelCloud, roiCloud);    // 복셀화
                // processPointCloudIn(inputCloud, roiCloud);    // 복셀화 X
                std::cout << "roi_in" << std::endl;
            }
            else {
                processPointCloudOut(voxelCloud, roiCloud);    // 복셀화
                // processPointCloudOut(inputCloud, roiCloud);    // 복셀화 X
                std::cout << "roi_out" << std::endl;
            }
            sensor_msgs::PointCloud2 outputPclComplete;
            pcl::toROSMsg(roiCloud, outputPclComplete);
            outputPclComplete.header.frame_id = "base_link";
            clusterPub_.publish(outputPclComplete);
            // ROS_INFO("Maximum x-coordinate of filtered points: %f", maxRoiX_);

            checkOdom_ = false;
            IncheckCurWaypointIndx_ = false;
            OutcheckCurWaypointIndx_ = false;
            maxRoiX_ = 0;

        }
    }

    void processPointCloudIn(const pcl::PointCloud<pcl::PointXYZI>& inputCloud, pcl::PointCloud<pcl::PointXYZI>& outputCloud)
    {
        float rsquare, x, y, z;
        int l, wIndx;
        bool boolCheck;

        for (const auto& point : inputCloud) {
            if (point.z < zThreshold_ && (fabs(point.y) > 0.5 || fabs(point.x) > 0.7))
            {
                pcl::PointXYZI transformedPoint;
                transformPoint(point, transformedPoint);

                for (l = 0; wayIndx_[l] != -100 && l < MAX_BUFF; l++)
                {
                    wIndx = wayIndx_[l];
                    rsquare = pow(globalInPathRadius_[wIndx] - radiusDim_, 2);
                    boolCheck = pow(globalInPathX_[wIndx] - transformedPoint.x, 2) +
                                pow(globalInPathY_[wIndx] - transformedPoint.y, 2) <= rsquare;

                    if (boolCheck) {
                        outputCloud.push_back(point);
                        maxRoiX_ = std::max(maxRoiX_, point.x);
                        break;
                    }
                }
            }
        }
    }

    void processPointCloudOut(const pcl::PointCloud<pcl::PointXYZI>& inputCloud, pcl::PointCloud<pcl::PointXYZI>& outputCloud)
    {
        float rsquare, x, y, z;
        int l, wIndx;
        bool boolCheck;

        for (const auto& point : inputCloud) {
            if (point.z < zThreshold_ && (fabs(point.y) > 0.5 || fabs(point.x) > 0.7))
            {
                pcl::PointXYZI transformedPoint;
                transformPoint(point, transformedPoint);

                for (l = 0; wayIndx_[l] != -100 && l < MAX_BUFF; l++)
                {
                    wIndx = wayIndx_[l];
                    rsquare = pow(globalOutPathRadius_[wIndx] - radiusDim_, 2);
                    boolCheck = pow(globalOutPathX_[wIndx] - transformedPoint.x, 2) +
                                pow(globalOutPathY_[wIndx] - transformedPoint.y, 2) <= rsquare;

                    if (boolCheck) {
                        outputCloud.push_back(point);
                        maxRoiX_ = std::max(maxRoiX_, point.x);
                        break;
                    }
                }
            }
        }
    }

    void transformPoint(const pcl::PointXYZI& inputPoint, pcl::PointXYZI& outputPoint) {
        outputPoint.x = htMat_[0] * inputPoint.x + htMat_[1] * inputPoint.y + htMat_[2] * inputPoint.z + htMat_[3];
        outputPoint.y = htMat_[4] * inputPoint.x + htMat_[5] * inputPoint.y + htMat_[6] * inputPoint.z + htMat_[7];
        outputPoint.z = htMat_[8] * inputPoint.x + htMat_[9] * inputPoint.y + htMat_[10] * inputPoint.z + htMat_[11];
    }

    void odomCallback(const nav_msgs::Odometry::ConstPtr& odometry) {
        if (checkReadPath_) {
            const auto& pose = odometry->pose.pose;
            const auto& orientation = pose.orientation;

            htMat_[0] = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z);
            htMat_[1] = 2.0 * (orientation.x * orientation.y - orientation.w * orientation.z);
            htMat_[2] = 2.0 * (orientation.x * orientation.z + orientation.w * orientation.y);
            htMat_[3] = pose.position.x;
            htMat_[4] = 2.0 * (orientation.x * orientation.y + orientation.w * orientation.z);
            htMat_[5] = 1.0 - 2.0 * (orientation.x * orientation.x + orientation.z * orientation.z);
            htMat_[6] = 2.0 * (orientation.y * orientation.z - orientation.w * orientation.x);
            htMat_[7] = pose.position.y;
            htMat_[8] = 2.0 * (orientation.x * orientation.z - orientation.w * orientation.y);
            htMat_[9] = 2.0 * (orientation.y * orientation.z + orientation.w * orientation.x);
            htMat_[10] = 1.0 - 2.0 * (orientation.x * orientation.x + orientation.y * orientation.y);
            htMat_[11] = pose.position.z;

            checkOdom_ = true;
        }
    }

    // PP전용
    // void waypointInfoCallback(const autocarz::WaypointInfo::ConstPtr& info) {
    //     if (checkReadPath_) {
    //         int curWay = info->indxIn;
    //         // std::cout<< curWay << std::endl;
    //         int i = 0;

    //         if (isLivox_) {
    //             wayIndx_[0] = curWay + roiNumStart_;
    //             if (wayIndx_[0] >= globalPathX_.size()) {
    //                 wayIndx_[0] -= globalPathX_.size();
    //             }

    //             for (i = 1; i < roiNum_ / interval_ + 1; i++) {
    //                 wayIndx_[i] = wayIndx_[i - 1] + interval_;
    //                 if (wayIndx_[i] >= globalPathX_.size()) {
    //                     wayIndx_[i] -= globalPathX_.size();
    //                 }
    //             }
    //         }
    //         else {
    //             int b = 0;
    //             wayIndx_[0] = curWay - roiNum_*3;
    //             if (wayIndx_[0] < 0) {
    //                 wayIndx_[0] += globalPathX_.size();
    //             }

    //             for (i = 1; i < 2 * roiNum_*3 / interval_ + 1; i++) {
    //                 wayIndx_[i] = wayIndx_[i - 1] + interval_;
    //                 if (wayIndx_[i] >= globalPathX_.size()) {
    //                     wayIndx_[i] -= globalPathX_.size();
    //                 }
    //             }
    //         }
            
    //         // Ensure we don't exceed the array bounds
    //         if (i + 1 < MAX_BUFF) {
    //             wayIndx_[i + 1] = -100;
    //         } else {
    //             ROS_WARN("Index exceeds MAX_BUFF limit, skipping assignment to wayIndx_");
    //         }

    //         checkCurWaypointIndx_ = true;
    //     }
    // }

    // MPC전용
    void InwaypointInfoCallback(const std_msgs::Int32::ConstPtr& info) {
        if (checkReadPath_) {
            int curWay = static_cast<int>(info->data);
            int i = 0;
            if (isLivox_) {
                wayIndx_[0] = curWay + roiNumStart_;
                if (wayIndx_[0] >= globalInPathX_.size()) {
                    wayIndx_[0] -= globalInPathX_.size();
                }

                for (i = 1; i < roiNum_ / interval_ + 1; i++) {
                    wayIndx_[i] = wayIndx_[i - 1] + interval_;
                    if (wayIndx_[i] >= globalInPathX_.size()) {
                        wayIndx_[i] -= globalInPathX_.size();
                    }
                }
            }
            else {
                int b = 0;
                wayIndx_[0] = curWay - roiNum_*3;
                if (wayIndx_[0] < 0) {
                    wayIndx_[0] += globalInPathX_.size();
                }

                for (i = 1; i < 2 * roiNum_*3 / interval_ + 1; i++) {
                    wayIndx_[i] = wayIndx_[i - 1] + interval_;
                    if (wayIndx_[i] >= globalInPathX_.size()) {
                        wayIndx_[i] -= globalInPathX_.size();
                    }
                }
            }
            
            // Ensure we don't exceed the array bounds
            if (i + 1 < MAX_BUFF) {
                wayIndx_[i + 1] = -100;
            } else {
                ROS_WARN("Index exceeds MAX_BUFF limit, skipping assignment to wayIndx_");
            }

            IncheckCurWaypointIndx_ = true;
        }
    }

    void OutwaypointInfoCallback(const std_msgs::Int32::ConstPtr& info) {
        if (checkReadPath_) {
            int curWay = static_cast<int>(info->data);
            // std::cout<< curWay << std::endl;
            int i = 0;
            if (isLivox_) {
                wayIndx_[0] = curWay + roiNumStart_;
                if (wayIndx_[0] >= globalOutPathX_.size()) {
                    wayIndx_[0] -= globalOutPathX_.size();
                }

                for (i = 1; i < roiNum_ / interval_ + 1; i++) {
                    wayIndx_[i] = wayIndx_[i - 1] + interval_;
                    if (wayIndx_[i] >= globalOutPathX_.size()) {
                        wayIndx_[i] -= globalOutPathX_.size();
                    }
                }
            }
            else {
                int b = 0;
                wayIndx_[0] = curWay - roiNum_*3;
                if (wayIndx_[0] < 0) {
                    wayIndx_[0] += globalOutPathX_.size();
                }

                for (i = 1; i < 2 * roiNum_*3 / interval_ + 1; i++) {
                    wayIndx_[i] = wayIndx_[i - 1] + interval_;
                    if (wayIndx_[i] >= globalOutPathX_.size()) {
                        wayIndx_[i] -= globalOutPathX_.size();
                    }
                }
            }
            
            // Ensure we don't exceed the array bounds
            if (i + 1 < MAX_BUFF) {
                wayIndx_[i + 1] = -100;
            } else {
                ROS_WARN("Index exceeds MAX_BUFF limit, skipping assignment to wayIndx_");
            }

            OutcheckCurWaypointIndx_ = true;
        }
    }
};

int main(int argc, char** argv)
{
    ros::init (argc, argv, "roi");
    PointCloudProcessor processor;
    ros::spin();
    return 0;
}
