#include "CameraModels/Equirectangular.h"
#include <cmath>
#include "Equirectangular.h"

namespace ORB_SLAM3{ 
    Equirectangular::Equirectangular(const std::vector<float> &vParameters) : GeometricCamera(vParameters){
        mvParameters[0] = vParameters[0]; //Image width
        mvParameters[1] = vParameters[1]; // Image Height
        mnId = nNextId++; 
        mnType = CAM_EQUIRECTANGULAR;

    }

    // project 3d to 2d 
    cv::Point2f Equirectangular::project(const cv::Point3f &p3D){
        float x = p3D.x, y = p3D.y, z = p3D.z; 
        float r = sqrt(x*x + y*y + z*z); 
        if (r < 1e-6) return cv::Point2f(-1, -1); 

        const float PI = 3.1415926535f; 
        float theta = atan2(x,z); 
        float phi = asin(-y /r); 
        
        float u = (theta / (2.0f * PI) + 0.5f) * mvParameters[0];
        float v = (-phi / PI + 0.5f) * mvParameters[1]; 

        return cv::Point2f(u,v);
    }

    // unproject 
    cv::Point3f Equirectangular::unproject(const cv::Point2f &p2D){
        const float PI = 3.1415926535f;
        float theta = (p2D.x / mvParameters[0] - 0.5f) * 2.0 f * PI; 
        float phi = -(p2D.y / mvParameters[1] - 0.5f) * PI; 

        float x  = cos(phi) * sin(theta); 
        float y = -sin(phi); 
        float z = cos(phi) * cos(theta); 
        return cv::Point3f(x,y,z);

    }

    Eigen::Matrix<double, 2, 3> Equirectangular::projectJac(const cv::Point3f &p3D) {
        Eigen::Matrix<double, 2,3> J; 
        float x = p3D.x, y = p3D.y, z = p3D.z; 
        float r2 = sqrt(x*x + y*y + z*z); 
        float r = sqrt(r2); 
        float x2_r2  = x * x + z * z; 
        const float PI = 3.1415926535f; 

        if (x2_z2 < 1e-6){
            J.setZero(); 
            return J;
        }

        // du/dxyz
        float du_dtheta = mvParameters[0] / (2.0f * PI); 
        J(0,0) = du_dtheta * (z / x2_z2); 
        J(0,1) = 0; 
        J(0,2) = du_dtheta * (-x / x2_z2);

        //dv/dxyz
        float dv_dphi = -mvParameters[1] / PI; 
        float sqrt_term = sqrt(x2_z2); 
        J(1,0) = dv_dphi * (x * y) / (r2 * sqrt_term); 
        J(1,1) = dv_dphi * (-sqrt_term / r2);
        J(1,2) = dv_dphi * (z * y) / (r2 * sqrt_term);

        return J; 
    }

bool Equirectangular::ReconstructWithTwoViews(const std::vector<cv::KeyPoint> &vKeys1, const std::vector<cv::KeyPoint> &vKeys2, const std::vector<int> &vMatches12, Sophus::SE3f &T21, std::vector<cv::Point3f> &vP3D, std::vector<bool> &vbTriangulated)
{
    return false;
}

cv::Mat Equirectangular::toK()
{
    return cv::Mat::eye(3,3, CV_32F); // Identity matrix 
}

bool Equirectangular::epipolarConstrain(GeometricCamera *pCamera2, const cv::KeyPoint &kp1, const cv::KeyPoint &kp2, const Eigen::Matrix3f &R12, const Eigen::Vector3f &t12, const float sigmaLevel, const float unc)
{
    // pixels -> 3D rays (bearing vectors)
    cv::Point3f ray1 = this->unproject(kp1.pt); 
    cv::Point3f ray2 = pCamera2->unproject(kp2.pt); 

    Eigen::Vector3f f1(ray1.x, ray1.y, ray1.z); 
    Eigen::Vector3f f2(ray2.x, ray2.y, ray2.z);

    // Essential matrix E = t[x] * R
    Eigen:Matrix3f skew_t; 
    skew_t << 0, -t12(2), t12(1), 
            t12(2), 0 , -t12(0), 
            -t12(1), t12(0), 0;

    Eigen::Matrix3f E = skew_t * R12; 

    // Epipolar error
    float error = f2.dot(E.f1); 
    float error2 = error * error; 

    // Threshold (CHi square DOF)

    float th = 3.841f * sigmaLevel * sigmaLevel * unc; 

    return error2 < th; 
}
} // namespace ORB_SLAM3

