#ifndef EKF_H_
#define EKF_H_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <spdlog/spdlog.h>
#include "spdlog/fmt/ostr.h"
#include "LocalizationHelpers.h"


using namespace Eigen;

class EKF {
    public:
        EKF(Vector3d x=Vector3d::Zero(), 
            MatrixXd P=MatrixXd::Identity(3, 3) * 1e-3,
            double alpha_1=0.01,
            double alpha_2=0.01,
            double alpha_3=0.01,
            double alpha_4=0.01);
        ~EKF();
        
        Vector3d x;
        MatrixXd P;
        void ekf_loop(Vector3d& u_t_1, const float& v_t, const float& w_t, const double& dt);
    private:
        //TODO: tune these noises (see config/ekf.yaml)
        double alpha_1;
        double alpha_2;
        double alpha_3;
        double alpha_4;
        static constexpr double kMaxDt = 0.5; // s, larger dt indicates a stale/duplicated message
        MatrixXd generate_Gt(const Vector3d& u_t_1, const float& v_t, const float& w_t, const double& dt);
        MatrixXd generate_Vt(const Vector3d& u_t_1, const float& v_t, const float& w_t, const double& dt);
        MatrixXd generate_Mt(const float& v_t, const float& w_t);
        void predict(const Vector3d& u_t_1, const float& v_t, const float& w_t, const double& dt);    
};  


#endif