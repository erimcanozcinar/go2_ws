#ifndef CONTACT_FORCE_TASK_HPP
#define CONTACT_FORCE_TASK_HPP

#include <array>
#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"
#include "legged_controllers/WBC/TaskSet/DynamicsTask.hpp"

// Temas kuvveti minimizasyonu (Bellicoso 2016, denklem 21)
//     min || λ - λ_des ||^2        (λ_des varsayılan 0)
//
// λ karar değişkeninde yoktur; DynamicsTask'tan λ = Aλ x + bλ alınır:
//     Aλ x = λ_des - bλ                                -> 3nc satır (uçuşta 0 satır)
// λ_des bacak bazında verilir (dünya çerçevesi); sadece yere basan bacakların değeri kullanılır.
//
// DynamicsTask her döngüde bu görevden ÖNCE güncellenmelidir (WBC'de _tasks sırası).
// Not: Eşitlik görevi olduğu için aynı seviyedeki diğer görevlerle w^2 ölçekli yarışır;
// birim N olduğundan (ivme görevleri m/s^2) küçük ağırlıkla kullanılmalıdır (ör. 0.01 - 0.1).
class ContactForceTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nVar = nu + nTau;

        ContactForceTask(DynamicsTask* _dynamicsTask, ContactModel* _contacts);
        ~ContactForceTask() = default;

        // İstenen temas kuvvetleri (bacak 0 RF, 1 LF, 2 RH, 3 LH; dünya çerçevesi)
        void setDesiredForces(const std::array<Eigen::Vector3d, ContactModel::nLeg>& _lambdaDes) { lambdaDes = _lambdaDes; }

    protected:
        void calcTaskEquality() override;

    private:
        DynamicsTask* dyn;
        ContactModel* contacts;

        std::array<Eigen::Vector3d, ContactModel::nLeg> lambdaDes;
};

#endif
