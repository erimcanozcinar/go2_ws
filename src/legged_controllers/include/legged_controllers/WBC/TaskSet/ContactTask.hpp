#ifndef CONTACT_TASK_HPP
#define CONTACT_TASK_HPP

#include "legged_controllers/WBC/TaskSet/Task.hpp"
#include "legged_controllers/WBC/TaskSet/ContactModel.hpp"

// Yere basan ayaklar hareket etmez (Bellicoso 2016, denklem 3 ve 16)
//     p̈_F = Js du + J̇s u = 0
//     [Js  0_{3nc x 12}] x = -J̇s u           -> 3nc satır (uçuşta 0 satır, görev etkisiz)
// DynamicsTask'ın hemen altında (veya aynı seviyede) olmalıdır.
class ContactTask : public Task {
    public:
        static constexpr int nu = 18;
        static constexpr int nTau = 12;
        static constexpr int nVar = nu + nTau;

        explicit ContactTask(ContactModel* _contacts);
        ~ContactTask() = default;

    protected:
        void calcTaskEquality() override;

    private:
        ContactModel* contacts;
};

#endif
