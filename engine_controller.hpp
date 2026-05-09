#pragma once // Предотвращение повторного включения (пусть будет на всякий)

#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/module.h> // Класс мог быть запущен как модуль (Было)
#include <px4_platform_common/module_params.h> // И иметь настройки (Было)
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp> // Таймер (Было)

#include <uORB/Subscription.hpp> // Позволяют обмениваться данными (Было)
#include <uORB/Publication.hpp> // с другими частями автопилота (Было)

/*
    Хотим создать модуль, который будет управлять двигателем: останавливать, контролировать датчики,
    запускать, следовательно, нам надо уметь читать команды извне, отправлять сигналы на дополнительные устройства,
    поэтому используем следующие 2 топика (типа каналы связи (неплохая аналогия с почтовым ящиком)):
*/

#include <uORB/topics/vehicle_command.h> // Чтобы принимать команды запуска/останова (Сами добавили)
#include <uORB/topics/actuator_servos.h> // Управлять сигналами на зажигание и стартер (Сами добавили)
#include <uORB/topics/engine_status.h> // вот отсюда все данные и получаются

// Явно заходим в пространство имен px4 перед объявлением класса
namespace px4 {

/*
 class EngineController, который реализует весь функционал управления двигателем
 Состояния: STOPPED, STARTING, RUNNING, FAILED
 Важно отметить: в PX4 принято разделять объявление с реализацией
 */
class EngineController : public ModuleBase<EngineController>, // Часть системы PX4, позволяет иметь команды из командной строки
                         public ModuleParams, // Позволяет иметь параметры
                         public ScheduledWorkItem // Встраивает в очередь задач (именно так мы добьемся периодичности выполнения)
{
    friend class EngineControllerTest;

// Все публичные методы еще от battery, так как они формируют стандартный интерфейс любого модуля PX4
public:
    EngineController(); // Конструктор
    ~EngineController() override; // Деструктор

    // Метод ниже запускается при введении engine_controller start
    static int task_spawn(int argc, char *argv[]); // Создает экземпляр класса и добавляет его в очередь задач (база)

    static int print_usage(const char *reason = nullptr); // К несчастью, без этого метода ничего не скомпилируется (он справку выводит)

    void updateParams() override; // Переопределение метода из базового класса, а вызывается он при обновлении параметров (пока не нужен)

private:
    void Run() override; 
    // Именно метод выше всю периодическую работу реализует

    // Состояния, перечисление со строгой типизацией
    enum class State {STOPPED, STARTING, RUNNING, FAILED};
    State _state{State::STOPPED}; // Эта переменная будет хранить текущее состояние, по умолчанию Stopped

    // hrt_abstime - тип абсолютного времени в PX4 (микросекунды с момента включения)

    // Время с момента входа в текущее состояние
    hrt_abstime _in_state_time{0}; // Объявление переменной внутри класса с одновременным присвоением значения

    // Момент, когда впервые была замечена неисправность у масла (для выдерживания задержки в 0,5 секунд)
    hrt_abstime _oil_pressure_low_start{0};
    hrt_abstime _oil_level_low_start{0};

    int  _start_attempts{0}; // Счетчик попыток

    bool _in_cooldown{false}; // Идет ли пауза между попытками

    bool _starter_on{false}; // Крутится ли сейчас стартер

    hrt_abstime _starter_start_time{0}; // Время, когда включился стартер при последней попытке

    // Подписки (принимает команды от)
    uORB::Subscription<vehicle_command_s> _vehicle_command_sub{ORB_ID(vehicle_command)};
    uORB::Subscription<engine_status_s> _engine_status_sub{ORB_ID(engine_status)}; // На новый топик подписались 
    // ORB_ID - превращает имя топика в уникальный числовой идентификатор

    // Публикации (отправляет сообщения в)
    uORB::Publication<actuator_servos_s> _actuator_controls_pub{ORB_ID(actuator_servos)}; 

    // Вспомогательные методы
    void handle_commands(); // Чтение, интерпретация команд
    void update_fsm(); // Реагирует на таймеры и датчики
    void publish_controls(bool ignition, bool starter); // Отправка команд Зажиганию и Стартеру
    void enter_state(State new_state); // Осуществление перехода между состояниями
};

} // namespace px4