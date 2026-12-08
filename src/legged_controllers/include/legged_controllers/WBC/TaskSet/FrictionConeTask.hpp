#ifndef FRICTION_CONE_TASK_HPP
#define FRICTION_CONE_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"
#include "legged_controllers/WBC/TaskSet/DynamicsTask.hpp"

// Sürtünme piramidi (Bellicoso 2016, denklem 31)
//     ( h - μ n)^T λ_i <= 0        (-h - μ n)^T λ_i <= 0
//     ( l - μ n)^T λ_i <= 0        (-l - μ n)^T λ_i <= 0
//     fMin <= n^T λ_i <= fMax                              (normal kuvvet sınırı, ek satır)
// n: zemin normali, h, l: zemin teğetleri (dünya çerçevesi).
//
// λ karar değişkeninde yoktur; DynamicsTask'tan λ = Aλ x + bλ alınır. Yere basan bacak i için
//     C λ_i = C Aλ_i x + C bλ_i   ->   lb - C bλ_i <= C Aλ_i x <= ub - C bλ_i
// Satır sayısı sabit 5*4 = 20: bacak i -> satır 5i..5i+4. Havadaki bacağın satırları
// D = 0, sınırlar ±INFTY (etkisiz). Böylece kontak değişince HQP boyutu değişmez.
//
// DynamicsTask her döngüde bu görevden ÖNCE güncellenmelidir (WBC'de _tasks sırası bunu sağlar).
class FrictionConeTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nVar = nu + nTau;
        static constexpr int nRowLeg = 5;

        FrictionConeTask(DynamicsTask* _dynamicsTask, ContactModel* _contacts, double _mu = 0.6);
        ~FrictionConeTask() = default;

        void setFrictionCoefficient(double _mu);
        // Dünya çerçevesinde zemin normali (eğim kestiriminden); normalize edilir
        void setTerrainNormal(const Eigen::Vector3d& _n);
        // n^T λ_i sınırları (üst sınır yoksa qpOASES::INFTY)
        void setNormalForceLimits(double _fMin, double _fMax);

    protected:
        void calcTaskInequality() override;

    private:
        void updateConeMatrix();

        DynamicsTask* dyn;
        ContactModel* contacts;

        double mu;
        double fMin, fMax;
        Eigen::Vector3d n = Eigen::Vector3d::UnitZ();

        Eigen::Matrix<double, nRowLeg, 3> C;         // bacak başına piramit satırları
        Eigen::Matrix<double, nRowLeg, 1> lbLeg, ubLeg;
};

#endif
