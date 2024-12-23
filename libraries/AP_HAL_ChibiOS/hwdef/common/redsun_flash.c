#include "../redsun405/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal.h"

// Initialize Flash and set readout protection
void Set_ReadOut_Protection_Level(void) {
    // Start the Flash unlock sequence
    HAL_FLASH_Unlock();
 
    // Start the Option Byte unlock sequence
    HAL_FLASH_OB_Unlock();
 
    // Configure Option Bytes and set RDP to Level 1
    FLASH_OBProgramInitTypeDef ob_config;
    HAL_FLASHEx_OBGetConfig(&ob_config);
    
    ob_config.OptionType = OPTIONBYTE_RDP;
    ob_config.RDPLevel = OB_RDP_LEVEL_1;  // Set RDP Level 1 protection
    
    // Apply configuration
    if (HAL_FLASHEx_OBProgram(&ob_config) == HAL_OK) {
        // Trigger Option Bytes reload
        HAL_FLASH_OB_Launch();
    }
 
    // Lock Option Byte and Flash operations to prevent further changes
    HAL_FLASH_OB_Lock();
    HAL_FLASH_Lock();
}
