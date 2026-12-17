#ifndef BASE_ORI_TASK_HPP
#define BASE_ORI_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"

// Gövde (taban) açısal hareket görevi (Bellicoso 2016, Tablo I: "Base angular motion")
//
// rbdyn GLOBAL + CLASSICAL:
//     u = [ω_W; ṗ_W; dq],   du = [ω̇_W; p̈_W; q̈]
// Bu yüzden taban açısal Jacobian'ı sabittir:
//     J = [I_3  0_3  0_{3x12}],   J̇ = 0      ->   ω̇_W = J du
//
// Yönelim hatası (dünya çerçevesi, SO(3) log map):
//     R_des = Rz(ψ) Ry(θ) Rx(φ),   e_R = log(R_des R^T)
// İstenen açısal ivme (PD + ileri besleme):
//     ω̇_des = ω̇_ref + Kp e_R + Kd (ω_ref - ω)
// Görev:
//     [J  0_{3x12}] x = ω̇_des                 -> 3 satır, sadece eşitlik
//
// updateTask(x_ref, dx_ref, ddx_ref): segment(3,3) kullanılır
//     x_ref   -> [roll, pitch, yaw]_des
//     dx_ref  -> ω_ref  (dünya çerçevesi)
//     ddx_ref -> ω̇_ref  (dünya çerçevesi)
class BaseOriTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        BaseOriTask(EstimatorData* _estData);
        ~BaseOriTask() = default;

    protected:
        void calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                      const Eigen::VectorXd& ddx_ref) override;
        void calcTaskEquality() override;

    private:
        EstimatorData* est;

        Eigen::Vector3d Kp = Eigen::Vector3d(100.0, 100.0, 100.0);
        Eigen::Vector3d Kd = Eigen::Vector3d(20.0, 20.0, 20.0);
};

#endif
