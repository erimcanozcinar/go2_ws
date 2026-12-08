#ifndef DYNAMICS_TASK_HPP
#define DYNAMICS_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"
#include "rbdyn/RigidBodyModel.hpp"

// Destek tutarlı hareket denklemi (Bellicoso 2016, denklem 2-7, 15)
//
//     x = [du(18); tau(12)]                         (denklem 14)
//     M du + h = S^T tau + Js^T λ                   (denklem 2)
//     Js^T = [Qc Qu] [R; 0]                          (denklem 4, QR)
//     Qu^T [-M  S^T] x = Qu^T h                      (denklem 15)   -> 18 - 3nc satır
//
// λ karar değişkeninde yoktur; x'ten doğrusal olarak geri hesaplanır (denklem 7):
//     λ = R^{-1} Qc^T (M du + h - S^T tau) = Aλ x + bλ
// Aλ, bλ sürtünme konisi (31) ve kuvvet minimizasyonu (21) görevlerinde kullanılır.
// λ, ContactModel::getStanceLegs() sırasıyla yığılmış, dünya çerçevesindeki ayak kuvvetleridir.
//
// Not: Bu görev hareketin kontak kısıtlarının null-space'inde kaldığını varsayar.
// ContactTask (Js du = -J̇s u) bir sonraki öncelikte (veya aynı seviyede) mutlaka bulunmalıdır.
class DynamicsTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nVar = nu + nTau;

        DynamicsTask(RigidBodyModel<double>* _rigidBodyModel, ContactModel* _contacts);
        ~DynamicsTask() = default;

        // λ = Aλ x + bλ   (3nc x 30, 3nc)
        const Eigen::MatrixXd& getForceMap() const { return Alambda; }
        const Eigen::VectorXd& getForceBias() const { return blambda; }
        Eigen::VectorXd getContactForces(const Eigen::VectorXd& x) const { return Alambda*x + blambda; }

        const Eigen::MatrixXd& getMassMatrix() const { return M; }
        const Eigen::VectorXd& getNonlinearities() const { return h; }
        const Eigen::MatrixXd& getSelectionMatrix() const { return S; }
        // |diag(R)|'nin en küçüğü; ~0 ise Js^T rank kaybetmiştir (gergin diz vb.)
        double getMinPivot() const { return minPivot; }

    protected:
        void calcTaskEquality() override;

    private:
        RigidBodyModel<double>* rbModel;
        ContactModel* contacts;

        Eigen::MatrixXd M, S;           // S = [0_{12x6}  I_12]
        Eigen::VectorXd h;
        Eigen::MatrixXd Qc, Qu, R;
        Eigen::MatrixXd MS;             // [M  -S^T]  (18 x 30)
        Eigen::MatrixXd Alambda;
        Eigen::VectorXd blambda;
        double minPivot = 0.0;
};

#endif
