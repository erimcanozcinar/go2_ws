#ifndef CONTACT_FORCE_TASK_HPP
#define CONTACT_FORCE_TASK_HPP

#include <array>
#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"

// Temas kuvveti takibi / minimizasyonu (Bellicoso 2016, denklem 21), doğrudan kuvvet değişkeni üzerinde
//     min || f - λ_des ||^2        (λ_des varsayılan 0)
//
// x = [du(18); tau(12); f(12)], bacak i'nin kuvveti sütun 30 + 3i:
//     f_i = λ_des,i                                    -> yerdeki bacak, 3 satır
// Satır sayısı sabit 12: havadaki bacağın satırları boştur (0 = 0).
// λ_des bacak bazında verilir (dünya çerçevesi); sadece yere basan bacakların değeri kullanılır.
//
// Not: Eşitlik görevi olduğu için aynı seviyedeki diğer görevlerle w^2 ölçekli yarışır;
// birim N olduğundan (ivme görevleri m/s^2) küçük ağırlıkla kullanılmalıdır (ör. 0.01 - 0.1).
class ContactForceTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nF = 12;             // temas kuvvetleri: 4 bacak x 3 (RF, LF, RH, LH), dünya çerçevesi
        static constexpr int nVar = nu + nTau + nF; // x = [du(18); tau(12); f(12)]

        explicit ContactForceTask(ContactModel* _contacts);
        ~ContactForceTask() = default;

        // İstenen temas kuvvetleri (bacak 0 RF, 1 LF, 2 RH, 3 LH; dünya çerçevesi)
        void setDesiredForces(const std::array<Eigen::Vector3d, ContactModel::nLeg>& _lambdaDes) { lambdaDes = _lambdaDes; }

    protected:
        void calcTaskEquality() override;

    private:
        ContactModel* contacts;

        std::array<Eigen::Vector3d, ContactModel::nLeg> lambdaDes;
};

#endif
