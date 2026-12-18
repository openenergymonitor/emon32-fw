#pragma once

#include <stddef.h>

/*! @brief Clear an interrupt and set enable */
void eicExtIntClrEn(const size_t extint);

/*! @brief Disable an interrupt */
void eicExtIntDis(const size_t extint);

/*! @brief Enable the External Interrupt Controller */
void eicEnable(void);

/*! @brief Setup the External Interrupt Controller */
void eicSetup(void);
