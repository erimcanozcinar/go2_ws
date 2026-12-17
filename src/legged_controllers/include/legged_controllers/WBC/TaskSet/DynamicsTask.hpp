#ifndef DYNAMICS_TASK_HPP
#define DYNAMICS_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"
#include "rbdyn/RigidBodyModel.hpp"

// Tam hareket denklemi, temas kuvveti karar değişkeni olarak
//
//     x = [du(18); tau(12); f(12)]
//     M du + h = S^T tau + J^T f
//     [M  -S^T  -J^T] x = -h                         -> 18 satır
//
// f: dört bacağın (RF, LF, RH, LH) dünya çerçevesindeki ayak kuvvetleri, bacak i -> sütun 30 + 3i.
// J: dört bacağın ayak Jacobian'ları alt alta (12 x 18).
//
// Not: Havadaki bacağın kuvveti burada serbesttir; ContactTask (yerdeki ayak: J_i du = -J̇_i u,
// havadaki ayak: f_i = 0) aynı seviyede mutlaka bulunmalıdır.
class DynamicsTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        DynamicsTask(RigidBodyModel<double>* _rigidBodyModel, ContactModel* _contacts);
        ~DynamicsTask() = default;

        const Eigen::MatrixXd& getMassMatrix() const { return M; }
        const Eigen::VectorXd& getNonlinearities() const { return h; }
        const Eigen::MatrixXd& getSelectionMatrix() const { return S; }

    protected:
        void calcTaskEquality() override;

    private:
        RigidBodyModel<double>* rbModel;
        ContactModel* contacts;

        Eigen::MatrixXd M, S;           // S = [0_{12x6}  I_12]
        Eigen::VectorXd h;
};

#endif
