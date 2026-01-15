#ifndef CAMERAMODELS_EQUIRECTANGULAR_H
#define CAMERAMODELS_EQUIRECTANGULAR_H

#include "GeometricCamera.h"
#include <opencv2/core/core.hpp>
#include <Eigen/Core>
#include <sophus/se3.hpp> 

namespace ORB_SLAM3 {

    class Equirectangular : public GeometricCamera {
    public: 
        Equirectangular() {}
        Equirectangular(const std::vector<float> &vParameters);
        ~Equirectangular() {}

        // Corrected Types (Point3f/Point2f capitalized)
        cv::Point2f project(const cv::Point3f &p3D) override; 
        cv::Point3f unproject(const cv::Point2f &p2D) override;
        Eigen::Matrix<double, 2, 3> projectJac(const cv::Point3f &p3D) override; 

        // Signature Match: Must use Sophus::SE3f T21, not cv::Mat
        bool ReconstructWithTwoViews(const std::vector<cv::KeyPoint>& vKeys1, 
                                     const std::vector<cv::KeyPoint>& vKeys2, 
                                     const std::vector<int> &vMatches12, 
                                     Sophus::SE3f &T21, 
                                     std::vector<cv::Point3f> &vP3D, 
                                     std::vector<bool> &vbTriangulated) override; 

        cv::Mat toK() override; 

        bool epipolarConstrain(GeometricCamera* pCamera2, 
                       const cv::KeyPoint &kp1, 
                       const cv::KeyPoint &kp2, 
                       const Eigen::Matrix3f& R12, 
                       const Eigen::Vector3f& t12, 
                       const float sigmaLevel, 
                       const float unc) override;

        float getWidth() { return mvParameters[0]; } 
        float getHeight() { return mvParameters[1]; } 
    
    private: 
        float mvParameters[2]; 
    };

}
#endif