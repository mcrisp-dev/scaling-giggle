#include "MCP3464R_driver.h"
// #include "stm32f0xx_hal_spi.h"
// #include "stm32f0xx_hal_gpio.h"
#include "stm32f042x6.h"
// #include "stm32f0xx_hal.h"
// #include "main.h"
#include "interface_module.h"
#include "main.h"

void MCP3464R_readRegister(char register_address, uint8_t* inboxBuffer) {
    uint16_t bytes_receive; // int16 because that's what HAL wants

    switch (register_address)
    {
    case MCP3464R_ADCDATA_REGISTER:
        bytes_receive = 2;
        break;
    case MCP3464R_SCAN_REGISTER:
        bytes_receive = 3;
        break;
    case MCP3464R_TIMER_REGISTER:
        bytes_receive = 3;
        break;
    case MCP3464R_16bRESERVED_REGISTER:
        bytes_receive = 2;
        break;
    case MCP3464R_24bRESERVED_REGISTER:
        bytes_receive = 3;
        break;
    default:
        bytes_receive = 1;
        break;
    }

    uint8_t command = MCP3464R_ADDR | register_address | MCP3464R_STATIC_READ;
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &command, 1, 100);
    HAL_SPI_Receive(&hspi2, inboxBuffer, bytes_receive, 100);
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_SET);
}

void MCP3464R_writeRegister(char register_address, uint8_t* register_contents) {
    uint16_t bytes_transmit; // int16 because that's what HAL wants

    switch (register_address)
    {
    case MCP3464R_SCAN_REGISTER:
        bytes_transmit = 3;
        break;
    case MCP3464R_TIMER_REGISTER:
        bytes_transmit = 3;
        break;
    default:
        bytes_transmit = 1;
        break;
    }

    uint8_t command = MCP3464R_ADDR | register_address | MCP3464R_INCREMENTAL_WRITE;

    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &command, 1, 100);
    HAL_SPI_Transmit(&hspi2, register_contents, bytes_transmit, 100);
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_SET);
}

void MCP3464R_init() {
    char reg;
    char set;

    char registers[] = {    MCP3464R_CONFIG0_REGISTER,
                            MCP3464R_CONFIG1_REGISTER,
                            MCP3464R_CONFIG2_REGISTER,
                            MCP3464R_CONFIG3_REGISTER,
                            MCP3464R_IRQ_REGISTER};

    char settings[] = { MCP3464R_CONFIG0_SETTINGS,
                        MCP3464R_CONFIG1_SETTINGS,
                        MCP3464R_CONFIG2_SETTINGS,
                        MCP3464R_CONFIG3_SETTINGS,
                        MCP3464R_IRQ_SETTINGS};

    for (uint8_t i = 0; i < 5; i++)
    {
        reg = registers[i];
        set = settings[i];
        MCP3464R_writeRegister(reg, &set);
    }
}

void MCP3464R_fastCommand(char command) {
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &command, 1, 100);
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_SET); 
}