#ifndef FOOT_SWING_TASK_HPP
#define FOOT_SWING_TASK_HPP

#include <vector>
#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"

// Havadaki (swing) ayakların hareket görevi (Bellicoso 2016, Tablo I: "Swing leg motion")
//
// Havadaki her bacak i için (ContactModel::isStance(i) == false), dünya çerçevesinde:
//     p̈_i = J_i du + J̇_i u
//     p̈_des = p̈_ref + Kp (p_ref - p_i) + Kd (ṗ_ref - ṗ_i)
// Görev:
//     [J_i  0_{3x12}] x = p̈_des - J̇_i u            -> 3 * (havadaki bacak sayısı) satır
// Tüm ayaklar yerdeyken 0 satır (görev etkisiz).
//
// J_i, J̇_i ContactModel'den gelir (getLegContactJac / getLegContactJacDot); bu yüzden
// ContactModel::update() her döngüde bu görevden ÖNCE çağrılmalıdır (WBC::run bunu yapar).
//
// updateTask(x_ref, dx_ref, ddx_ref): bacak i için segment(6 + 3i, 3) kullanılır
//     x_ref   -> p_ref   (dünya çerçevesi)
//     dx_ref  -> ṗ_ref   (dünya çerçevesi)
//     ddx_ref -> p̈_ref   (dünya çerçevesi)
class FootSwingTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        FootSwingTask(ContactModel* _contacts, EstimatorData* _estData);
        ~FootSwingTask() = default;

        const std::vector<int>& getSwingLegs() const { return swing; }

    protected:
        void calcTask(const Eigen::VectorXd& x_ref, const Eigen::VectorXd& dx_ref,
                      const Eigen::VectorXd& ddx_ref) override;
        void calcTaskEquality() override;

    private:
        ContactModel* contacts;
        EstimatorData* est;

        std::vector<int> swing;     // havadaki bacakların indeksleri

        Eigen::Vector3d Kp = Eigen::Vector3d(350.0, 350.0, 350.0);
        Eigen::Vector3d Kd = Eigen::Vector3d(35.0, 35.0, 35.0);
};

#endif
