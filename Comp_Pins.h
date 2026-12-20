/**
 * \author Mr.Nobody
 * \file Comp_Pins.h
 * \ingroup Comp
 * \brief Comp module input and output lists
 *
 * The pins of the inputs and of the outputs come from the STM32CubeMX database (COMPx_INP /
 * COMPx_INM / COMPx_OUT, alternate function of COMPx_OUT): they are the same on every STM32H7
 * line with the comparators (checked for the 22 lines against the database by the STM32H7
 * port). The selection codes come from the reference manuals (RM0433, RM0399, RM0455,
 * RM0468 chapter COMP, registers COMP_CFGR1 / COMP_CFGR2): non-inverting input = bit 0 INPSEL
 * (INP1 / INP2), bit 1 INP2SEL (DAC2 channel 1, STM32H7A3 / H7B0 / H7B3 only); inverting input =
 * INMSEL[3:0] with bit 4 SCALEN and bit 5 BRGEN. The inverting inputs 8 / 9 (INMSEL 1000 / 1001)
 * exist only on STM32H7A3 / H7B0 / H7B3 (RM0455), they are guarded with INP2SEL, the field of the
 * same comparator version. STM32H7R / STM32H7S have no comparator: every list holds only its
 * *_UNUSED item there.
 *
 */

#ifndef COMP_COMP_PINS_H
#define COMP_COMP_PINS_H
/* ============================== INCLUDES ================================== */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
/* ============================== TYPEDEFS ================================== */

/**
 * \brief List of the non-inverting inputs of the comparators (pins and internal signals of the device
 *        line, the DAC2 input exists only on STM32H7A3 / H7B0 / H7B3)
 */
typedef enum
{
#if defined(COMP1)
    COMP_INPUT_PLUS_COMP1_IO1      = COMP_INPUT_IO_ENC( COMP_INST_1, 0x00u, GPIO_PORT_B, GPIO_PIN_ID_0  ), /**< PB0  */
    COMP_INPUT_PLUS_COMP1_IO2      = COMP_INPUT_IO_ENC( COMP_INST_1, 0x01u, GPIO_PORT_B, GPIO_PIN_ID_2  ), /**< PB2  */
#endif
#if defined(COMP2)
    COMP_INPUT_PLUS_COMP2_IO1      = COMP_INPUT_IO_ENC( COMP_INST_2, 0x00u, GPIO_PORT_E, GPIO_PIN_ID_9  ), /**< PE9  */
    COMP_INPUT_PLUS_COMP2_IO2      = COMP_INPUT_IO_ENC( COMP_INST_2, 0x01u, GPIO_PORT_E, GPIO_PIN_ID_11 ), /**< PE11 */
#endif
#if defined(COMP_CFGRx_INP2SEL)
    COMP_INPUT_PLUS_COMP1_DAC2_CH1 = COMP_INPUT_INT_ENC( COMP_INST_1, 0x02u ), /**< DAC2 channel 1 output */
#endif
    COMP_INPUT_PLUS_UNUSED = COMP_INPUT_INT_ENC( COMP_INST_NONE, 0x3Fu ) /**< No input */
}   comp_InputPlus_t;


/**
 * \brief List of the inverting inputs of the comparators (pins, DAC channels and the internal reference
 *        with its fractions; the inputs 8 / 9 exist only on STM32H7A3 / H7B0 / H7B3, the module does not
 *        enable their source)
 */
typedef enum
{
#if defined(COMP1)
    COMP_INPUT_MINUS_COMP1_IO1 = COMP_INPUT_IO_ENC( COMP_INST_1, 0x06u, GPIO_PORT_B, GPIO_PIN_ID_1  ), /**< PB1  */
    COMP_INPUT_MINUS_COMP1_IO2 = COMP_INPUT_IO_ENC( COMP_INST_1, 0x07u, GPIO_PORT_C, GPIO_PIN_ID_4  ), /**< PC4  */
#endif
#if defined(COMP2)
    COMP_INPUT_MINUS_COMP2_IO1 = COMP_INPUT_IO_ENC( COMP_INST_2, 0x06u, GPIO_PORT_E, GPIO_PIN_ID_10 ), /**< PE10 */
    COMP_INPUT_MINUS_COMP2_IO2 = COMP_INPUT_IO_ENC( COMP_INST_2, 0x07u, GPIO_PORT_E, GPIO_PIN_ID_7  ), /**< PE7  */
#endif
#if defined(COMP1)
    COMP_INPUT_MINUS_DAC1_CH1               = COMP_INPUT_INT_ENC( COMP_INST_ALL, 0x04u ), /**< DAC1 channel 1 output */
    COMP_INPUT_MINUS_DAC1_CH2               = COMP_INPUT_INT_ENC( COMP_INST_ALL, 0x05u ), /**< DAC1 channel 2 output */
#endif
#if defined(COMP_CFGRx_INP2SEL)
    COMP_INPUT_MINUS_COMP1_TEMPERATURE      = COMP_INPUT_INT_ENC( COMP_INST_1  , 0x08u ), /**< Temperature monitoring */
    COMP_INPUT_MINUS_COMP1_VBAT_QUARTER     = COMP_INPUT_INT_ENC( COMP_INST_1  , 0x09u ), /**< VBAT / 4              */
    COMP_INPUT_MINUS_COMP2_DAC2_CH1         = COMP_INPUT_INT_ENC( COMP_INST_2  , 0x08u ), /**< DAC2 channel 1 output */
    COMP_INPUT_MINUS_COMP2_VDDA             = COMP_INPUT_INT_ENC( COMP_INST_2  , 0x09u ), /**< VDDA                  */
#endif
#if defined(COMP1)
    COMP_INPUT_MINUS_VREFINT_QUARTER        = COMP_INPUT_INT_ENC( COMP_INST_ALL, 0x30u ), /**< 1/4 of VREFINT        */
    COMP_INPUT_MINUS_VREFINT_HALF           = COMP_INPUT_INT_ENC( COMP_INST_ALL, 0x31u ), /**< 1/2 of VREFINT        */
    COMP_INPUT_MINUS_VREFINT_THREE_QUARTERS = COMP_INPUT_INT_ENC( COMP_INST_ALL, 0x32u ), /**< 3/4 of VREFINT        */
    COMP_INPUT_MINUS_VREFINT                = COMP_INPUT_INT_ENC( COMP_INST_ALL, 0x13u ), /**< VREFINT               */
#endif
    COMP_INPUT_MINUS_UNUSED = COMP_INPUT_INT_ENC( COMP_INST_NONE, 0x3Fu ) /**< No input */
}   comp_InputMinus_t;


/**
 * \brief List of the output pins of the comparators (STM32CubeMX database, alternate function 13
 *        COMPx_OUT, the same on every STM32H7 line with the comparators)
 */
typedef enum
{
#if defined(COMP1)
    COMP_OUT_PIN_COMP1_PC5  = COMP_OUT_ENC( COMP_INST_1, GPIO_PORT_C, GPIO_PIN_ID_5 , GPIO_ALT_FUNC_13 ), /**< PC5  */
    COMP_OUT_PIN_COMP1_PE12 = COMP_OUT_ENC( COMP_INST_1, GPIO_PORT_E, GPIO_PIN_ID_12, GPIO_ALT_FUNC_13 ), /**< PE12 */
#endif
#if defined(COMP2)
    COMP_OUT_PIN_COMP2_PE8  = COMP_OUT_ENC( COMP_INST_2, GPIO_PORT_E, GPIO_PIN_ID_8 , GPIO_ALT_FUNC_13 ), /**< PE8  */
    COMP_OUT_PIN_COMP2_PE13 = COMP_OUT_ENC( COMP_INST_2, GPIO_PORT_E, GPIO_PIN_ID_13, GPIO_ALT_FUNC_13 ), /**< PE13 */
#endif
    COMP_OUT_PIN_UNUSED = COMP_OUT_PIN_NONE_CODE /**< No pin */
}   comp_OutPin_t;

#endif /* COMP_COMP_PINS_H */
