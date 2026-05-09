#include "engine_controller.hpp"

#include <px4_platform_common/log.h> // Оставили от battery
#include <drivers/drv_hrt.h> // Аналогично

// Эти строки обязательны для корректной работы ModuleBase в пространстве имен PX4
using namespace px4;

// Везде, где видим TIME_SINCE(x) меняем на выражение в скобках
// hrt_absolute_time() - вычисляет время с момента включения полетного контроллера
#define TIME_SINCE(t) (hrt_absolute_time() - (t))

// Константы (позже можно вынести в параметры)
static constexpr hrt_abstime STARTER_TIMEOUT = 5_s;       // 5 секунд работы стартера
static constexpr hrt_abstime COOLDOWN_TIME   = 10_s;      // пауза между попытками
static constexpr int         MAX_ATTEMPTS     = 3;        // максимум попыток запуска
static constexpr hrt_abstime OIL_PRESSURE_DELAY = 2_s;    // игнорируем давление первые 2 секунды после запуска
static constexpr hrt_abstime OIL_FAULT_DELAY    = 500_ms; // 0.5 сек удержания ошибки масла

// Реализация конструктора, то есть когда кто-то объект класса создает,
// то его параметры должны быть значениями ниже проинициализированы
EngineController::EngineController() :
    ModuleParams(nullptr), // Параметров пока нет
    ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::hp_default) {}

// Реализация деструктора
EngineController::~EngineController()
{
    // Отключаемся от очереди работ
    ScheduleClear();
}

// Функция, если явно не пропишем, что она является методом класса, потеряем доступ к приватным понял
int EngineController::task_spawn(int argc, char *argv[])
{
    EngineController *instance = new EngineController();

    // Проверка на то, что память действительно выделилась (на случай нехватки оперативки)
    if (instance) {
        _object.store(instance); // _object взяли из базового класса ModuleBase
        _task_id = task_id_is_work_queue; // В системе PX4 это поле с подчеркиванием
        instance->ScheduleNow();
        return PX4_OK;
    }
    else {return PX4_ERROR;}
}

//----скопировали--из--battery--и--реализацию--удалили----//
int EngineController::print_usage(const char *reason) 
{
    if (reason) {
        PX4_WARN("%s\n", reason);
    }

    PRINT_MODULE_DESCRIPTION(
        R"DESCR_STR(
### Description
Модуль управления двигателем внутреннего сгорания (ICE).
)DESCR_STR");

    PRINT_MODULE_USAGE_NAME("engine_controller", "controller");
    PRINT_MODULE_USAGE_COMMAND("start");
    PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

    return 0;
}

void EngineController::updateParams()
{
    ModuleParams::updateParams();
    // Здесь можно будет читать параметры, если они будут
}

// !!!!!!!!!!!!!!!!!!!!! //
void EngineController::Run()
{
    if (should_exit()) {
        ScheduleClear();
        exit_and_cleanup();
        return;
    }

    // Обрабатываем входящие команды
    handle_commands();

    // Обновляем состояние конечного автомата
    update_fsm();

    // Планируем следующий вызов (период 10 мс)
    ScheduleDelayed(10_ms);
}

// Обработка команд 
void EngineController::handle_commands()
{
    vehicle_command_s cmd; // Локальную структуру создали
    while (_vehicle_command_sub.update(&cmd)) { // цикл нужен для обработки всех накопившихся команд
        // Проверяем, что команда предназначена для двигателя
        // В реальности нужно выбрать свой идентификатор команды
        if (cmd.command == vehicle_command_s::VEHICLE_CMD_CUSTOM_0) {
            if ((int)cmd.param1 == 1) {  // param1 == 1.0 -> запуск !!!
                if (_state == State::STOPPED) {
                    PX4_INFO("Engine start command received"); // Штатный макрос для вывода сообщений в логи
                    enter_state(State::STARTING);
                } else {
                    PX4_WARN("Start ignored: not in STOPPED state");
                }
            } else if ((int)cmd.param1 == 0) { // param1 == 0.0 -> останов !!!
                if (_state == State::STARTING || _state == State::RUNNING) {
                    PX4_INFO("Engine stop command received");
                    enter_state(State::STOPPED);
                }
            }
        }
    }
}

// Помогает в реализации перехода между состояниями (физически их переключаем вызываем publish_controsls)
// Убираем все, что связано с предыдущим состоянием и переходим в новое
void EngineController::enter_state(State new_state)
{
    // Выход из текущего состояния (если нужно)
    switch (_state) {
    case State::STARTING:
        // При выходе из STARTING гарантированно выключаем стартер
        _starter_on = false;
        publish_controls(false, false);
        break;
    case State::RUNNING:
        // При выходе из RUNNING выключаем зажигание
        publish_controls(false, false);
        break;
    default:
        break;
    }

    // Переходим в новое состояние
    _state = new_state;
    _in_state_time = hrt_absolute_time();

    // Вход в новое состояние
    switch (_state) {
    case State::STOPPED:
        _starter_on = false;
        _in_cooldown = false;
        publish_controls(false, false);
        _start_attempts = 0;
        PX4_INFO("State: STOPPED");
        break;

    case State::STARTING:
        _starter_on = true;
        _in_cooldown = false;
        _starter_start_time = hrt_absolute_time();
        publish_controls(true, true);
        _start_attempts++;
        PX4_INFO("State: STARTING (attempt %d)", _start_attempts);
        break;


    case State::RUNNING:
        // Выключаем стартер, зажигание остаётся включённым (на протяжении всей работы двигателя)
        _starter_on = false;
        publish_controls(true, false);
        PX4_INFO("State: RUNNING");
        break;

    case State::FAILED:
        // Всё выключаем
        _starter_on = false;
        publish_controls(false, false);
        PX4_ERR("State: FAILED");
        break;
    }
}

// Эта функция существует чисто для согласования с остальной системой PX-4, логики конечных автоматов в ней нет
void EngineController::publish_controls(bool ignition, bool starter)
{
    // инициализация структурки с обнулением ее полей
    // Используем стандартные поля для управления
    // канал 0: зажигание
    // канал 1: стартер
    actuator_servos_s act{};
    act.timestamp = hrt_absolute_time();
    // В структуре actuator_servos_s поле называется control (массив)
    act.control[0] = ignition ? 1.0f : -1.0f;
    act.control[1] = starter  ? 1.0f : -1.0f;
    _actuator_controls_pub.publish(act);
}

//!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!//
void EngineController::update_fsm() // Именно тут датчики и проверяются 
{
    // Если в состоянии FAILED, то ничего не делаем, ждём перезапуска
    if (_state == State::FAILED) {
        return;
    }

    // Получаем текущие показания датчиков
    // engine_status_s — это тип структуры, который PX4 автоматически сгенерировал из нашего файла
    // engine_status.msg во время сборки
    engine_status_s engine_status; // Вот тут и будут данные лежать 
    bool generator_voltage_present = false;
    bool oil_level_low = false;
    bool oil_pressure_low = false;

    if (_engine_status_sub.update(&engine_status)) {
        generator_voltage_present = engine_status.generator_voltage_present;
        oil_level_low = engine_status.oil_level_low;
        oil_pressure_low = engine_status.oil_pressure_low;
    }

    // Проверка ошибок масла (для всех состояний кроме STOPPED и FAILED)
    if (_state == State::STARTING || _state == State::RUNNING) {
        if (oil_level_low) { // Если датчик показывает низкий уровнень масла
            if (_oil_level_low_start == 0) { // И таймер равен 0
                _oil_level_low_start = hrt_absolute_time();
            } else if (TIME_SINCE(_oil_level_low_start) > OIL_FAULT_DELAY) {
                PX4_ERR("Oil level low fault");
                enter_state(State::FAILED);
                return;
            }
        } else {
            _oil_level_low_start = 0;
        }

        // Давление масла проверяем только в RUNNING, и только после задержки
        if (_state == State::RUNNING && TIME_SINCE(_in_state_time) > OIL_PRESSURE_DELAY) {
            if (oil_pressure_low) {
                if (_oil_pressure_low_start == 0) {
                    _oil_pressure_low_start = hrt_absolute_time();
                } else if (TIME_SINCE(_oil_pressure_low_start) > OIL_FAULT_DELAY) {
                    PX4_ERR("Oil pressure low fault");
                    enter_state(State::FAILED);
                    return;
                }
            } else {
                _oil_pressure_low_start = 0;
            }
        }
    }

    // Сам конечный автомат
    switch (_state) {
    case State::STOPPED:
        // Ожидание команды (обрабатывается в handle_commands)
        break;

    case State::STARTING:
    {
        // Проверяем, есть ли напряжение генератора
        if (generator_voltage_present) {
            enter_state(State::RUNNING);
            return;
        }

        // Если стартер крутится дольше положенного — выключаем его и начинаем охлаждение
        if (_starter_on && TIME_SINCE(_starter_start_time) > STARTER_TIMEOUT) {
            _starter_on = false;
            publish_controls(true, false);   // зажигание оставляем, стартер выключаем
            _in_cooldown = true;
            PX4_INFO("Starter timeout, attempt %d", _start_attempts);
        }

        // Если стартер выключен и идёт охлаждение, ждём окончания паузы
        if (!_starter_on && _in_cooldown) {
            if (TIME_SINCE(_starter_start_time) > STARTER_TIMEOUT + COOLDOWN_TIME) {
                if (_start_attempts < MAX_ATTEMPTS) {
                    // Начинаем следующую попытку
                    _in_cooldown = false;
                    _starter_on = true;
                    _starter_start_time = hrt_absolute_time();
                    publish_controls(true, true);
                    _start_attempts++;
                    PX4_INFO("Starting attempt %d after cooldown", _start_attempts);
                } else {
                    PX4_ERR("Max start attempts exceeded");
                    enter_state(State::FAILED);
                }
            }
        }
    }
    break;

    case State::RUNNING:
        // Проверка на команду стоп (уже в handle_commands)
        // Всё остальное — мониторинг масла выше
        break;

    case State::FAILED:
        // Вакуум
        break;
    }
}