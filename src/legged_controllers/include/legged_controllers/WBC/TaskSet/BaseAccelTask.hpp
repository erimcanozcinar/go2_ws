#ifndef BASE_ACCEL_TASK_HPP
#define BASE_ACCEL_TASK_HPP

#include <array>
#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "rbdyn/RigidBodyModel.hpp"

// Centroidal momentum (gövde ivmesi) görevi — legged_control formulateBaseAccelTask karşılığı
//
// rbdyn: h_G = A_G u,   ḣ_G = A_G du + Ȧ_G u,   h_G = [k (açısal, CoM etrafında); l (doğrusal)]
// (dünya eksenleri, CoM'da). u = [ω_W; ṗ_W; dq].
//
// Görev (6 satır):   A_b^{-1} [A_G  0_{6x12}] x = A_b^{-1} (ḣ_des - Ȧ_G u)   (A_b = A_G'nin taban sütunları)
//
// ḣ_des iki yoldan gelebilir:
//   1) PD (varsayılan):   l̇_des = m (c̈_ref + Kp (c_ref - c) + Kd (ċ_ref - ċ))
//                          k̇_des = I_G (ω̇_ref + Kp e_R + Kd (ω_ref - ω))
//   2) İstenen temas kuvvetlerinden (MPC / denge QP'si):  setDesiredForces(...)
//                          l̇_des = Σ f_i + m g,   k̇_des = Σ (p_i - c) x f_i
class BaseAccelTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        BaseAccelTask(RigidBodyModel<double>* _rigidBodyModel, EstimatorData* _estData);
        ~BaseAccelTask() = default;

        // Kuvvet modu: f_i ve p_i dünya çerçevesinde; havadaki bacak için f_i = 0 verin.
        // Her döngüde updateTask()'tan önce çağrılmalı; çağrılmazsa PD modu kullanılır.
        void setDesiredForces(const std::array<Eigen::Vector3d,4>& f, const std::array<Eigen::Vector3d,4>& pFootWorld);

        double getMass() const { return mass; }
        const Eigen::Vector3d& getCoM() const { return com; }
        const Eigen::Vector3d& getCoMVel() const { return dcom; }

    protected:
        void calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                      const Eigen::VectorXd& ddx_ref) override;
        void calcTaskEquality() override;

    private:
        RigidBodyModel<double>* rbModel;
        EstimatorData* est;

        Eigen::MatrixXd AG, dAG;            // 6 x 18
        double mass = 0.0;
        Eigen::Vector3d com, dcom;          // dünya
        Eigen::Matrix<double,6,1> hdotDes;  // [k̇; l̇]

        bool forceMode = false;
        std::array<Eigen::Vector3d,4> fDes, pFoot;

        Eigen::Vector3d KpLin = Eigen::Vector3d(100.0, 100.0, 100.0);
        Eigen::Vector3d KdLin = Eigen::Vector3d(20.0, 20.0, 20.0);
        Eigen::Vector3d KpAng = Eigen::Vector3d(100.0, 100.0, 100.0);
        Eigen::Vector3d KdAng = Eigen::Vector3d(20.0, 20.0, 20.0);
};

#endif
