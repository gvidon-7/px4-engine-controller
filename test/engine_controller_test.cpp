#include <gtest/gtest.h>
#include "engine_controller.hpp"

// По сути это класс, который подготавливает все необходимое для тестов 
class EngineControllerTest : public testing::Test
{
protected:
    EngineController cur_engine;   // наш модуль

    // Метод-посредник. 
    // Так как EngineControllerTest — друг (friend) для EngineController,
    // он может читать приватные поля. А макрос TEST_F сможет вызвать этот метод.
    EngineController::State get_current_state() {
        return cur_engine._state;
    }
};

// TEST_F создает подкласс от EngineControllerTest
TEST_F(EngineControllerTest, InitialStateIsStopped)
{
    // Этот тест проверяет, что после создания модуль находится в STOPPED.
    // Используем наш метод-посредник для проверки
    EXPECT_EQ(get_current_state(), EngineController::State::STOPPED);
}

/*
    Совет: если захочешь проверить переходы состояний, 
    тебе нужно будет вызывать методы cur_engine.handle_commands() 
    или напрямую переключать через прослойку в этом классе.
*/