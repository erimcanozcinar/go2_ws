#ifndef JOINT_TORQUE_TASK_HPP
#define JOINT_TORQUE_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"

// Eklem tork limitleri (Bellicoso 2016, Tablo I: "Torque limits")
//     tau_min <= tau <= tau_max
//     D = [0_{12x18}  I_12],   lb = tau_min,   ub = tau_max      -> 12 satır, sadece eşitsizlik
//
// tau, rbdyn eklem sırasıdır: bacak i (0 RF, 1 LF, 2 RH, 3 LH) için [hip, thigh, calf].
// Limitler sabit olduğu için D, lb, ub constructor'da (veya setTorqueLimits ile) bir kez kurulur.
class JointTorqueTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        // Bacak başına simetrik limit [hip, thigh, calf] (Go2: 23.7, 23.7, 35.55 Nm)
        explicit JointTorqueTask(const Eigen::Vector3d& tauMaxLeg = Eigen::Vector3d(23.7, 23.7, 35.55));
        ~JointTorqueTask() = default;

        // Eklem başına limit (12'lik vektörler, tauMin <= tauMax)
        void setTorqueLimits(const Eigen::VectorXd& tauMin, const Eigen::VectorXd& tauMax);
};

#endif
