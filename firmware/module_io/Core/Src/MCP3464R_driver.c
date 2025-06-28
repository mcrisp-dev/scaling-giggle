#include "MCP3464R_driver.h"
// #include "stm32f0xx_hal_spi.h"
// #include "stm32f0xx_hal_gpio.h"
#include "stm32f042x6.h"
// #include "stm32f0xx_hal.h"
// #include "main.h"
#include "interface_module.h"
#include "main.h"

void MCP3464R_readRegister(uint8_t registerAddress, uint8_t *inboxBuffer) {
    uint16_t bytes_receive;

    switch (registerAddress)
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

    const uint8_t command = MCP3464R_ADDR | registerAddress | MCP3464R_STATIC_READ;
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, (uint8_t *) &command, 1, 100);
    HAL_SPI_Receive(&hspi2, inboxBuffer, bytes_receive, 100);
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_SET);
}

void MCP3464R_writeRegister(uint8_t register_address, uint8_t register_contents) {
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_RESET);
    // HAL_SPI_Transmit(&hspi2, (uint8_t *) register_address, 1, 100);
    // HAL_SPI_Transmit(&hspi2, (uint8_t *) register_contents, 1, 100);
    // HAL_SPI_Transmit(&hspi2, (uint8_t *) register_address, 1, 100);
    // HAL_SPI_Transmit(&hspi2, register_contents, 1, 100);
    HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_SET);

    // HAL_Delay(10);
    // uprintf("Command: %p\n", MCP3464R_WRITE_MUX);
    // uprintf("Command: %p\n", MCP3464R_MUX_VDD_TO_AGND);
    // HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_RESET);
    // HAL_SPI_Transmit(&hspi2, (uint8_t *) MCP3464R_WRITE_MUX, 1, 100);
    // write_status_code = HAL_SPI_Transmit(&hspi2, (uint8_t *) MCP3464R_MUX_VDD_TO_AGND, 1, 100);
    // HAL_GPIO_WritePin(CTRL_GPIO_Port, CTRL_Pin, GPIO_PIN_SET);
}

// void MCP3464R_fastCommand() {

// }