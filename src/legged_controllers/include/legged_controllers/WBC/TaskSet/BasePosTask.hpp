#ifndef BASE_POS_TASK_HPP
#define BASE_POS_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"

// Gövde (taban) doğrusal hareket görevi (Bellicoso 2016, Tablo I: "Base linear motion")
//
// rbdyn GLOBAL + CLASSICAL:
//     genCoord = [quat(4); p_W(3); q(12)],   u = [ω_W; ṗ_W; dq],   du = [ω̇_W; p̈_W; q̈]
// Bu yüzden taban konum Jacobian'ı sabittir:
//     J = [0_3  I_3  0_{3x12}],   J̇ = 0      ->   p̈_W = J du
//
// İstenen ivme (PD + ileri besleme):
//     p̈_des = p̈_ref + Kp (p_ref - p) + Kd (ṗ_ref - ṗ)
// Görev:
//     [J  0_{3x12}] x = p̈_des                 -> 3 satır, sadece eşitlik
//
// updateTask(x_ref, dx_ref, ddx_ref): dünya çerçevesinde 3'lük p_ref, ṗ_ref, p̈_ref.
class BasePosTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        BasePosTask(EstimatorData* _estData);
        ~BasePosTask() = default;

    protected:
        void calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                      const Eigen::VectorXd& ddx_ref) override;
        void calcTaskEquality() override;

    private:
        EstimatorData* est;

        Eigen::Vector3d Kp = Eigen::Vector3d(100.0, 100.0, 100.0);
        Eigen::Vector3d Kd = Eigen::Vector3d(10.0, 10.0, 10.0);
};

#endif
