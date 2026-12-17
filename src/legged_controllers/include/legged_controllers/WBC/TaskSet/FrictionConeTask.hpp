#ifndef FRICTION_CONE_TASK_HPP
#define FRICTION_CONE_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"

// Sürtünme piramidi (Bellicoso 2016, denklem 31), doğrudan kuvvet değişkeni f_i üzerinde
//     ( h - μ n)^T f_i <= 0        (-h - μ n)^T f_i <= 0
//     ( l - μ n)^T f_i <= 0        (-l - μ n)^T f_i <= 0
//     fMin <= n^T f_i <= fMax                              (normal kuvvet sınırı, ek satır)
// n: zemin normali, h, l: zemin teğetleri (dünya çerçevesi).
//
// x = [du(18); tau(12); f(12)], bacak i'nin kuvveti sütun 30 + 3i:
//     lbLeg <= C f_i <= ubLeg
// Satır sayısı sabit 5*4 = 20: bacak i -> satır 5i..5i+4. Havadaki bacağın satırları
// D = 0, sınırlar ±INFTY (etkisiz). Böylece kontak değişince HQP boyutu değişmez.
class FrictionConeTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]
        static constexpr int nRowLeg = 5;

        explicit FrictionConeTask(ContactModel* _contacts, double _mu = 0.6);
        ~FrictionConeTask() = default;
        
        // Dünya çerçevesinde zemin normali (eğim kestiriminden); normalize edilir
        void setTerrainNormal(const Eigen::Vector3d& _n);

    protected:
        void calcTaskInequality() override;

    private:
        void updateConeMatrix();

        ContactModel* contacts;

        double mu;
        double fMin, fMax;
        Eigen::Vector3d n = Eigen::Vector3d::UnitZ();

        Eigen::Matrix<double, nRowLeg, 3> C;         // bacak başına piramit satırları
        Eigen::Matrix<double, nRowLeg, 1> lbLeg, ubLeg;
};

#endif
