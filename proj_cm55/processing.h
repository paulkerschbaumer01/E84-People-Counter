#ifndef PROCESSING_H
#define PROCESSING_H

#include <arm_mve_types.h>
//#include <cmath>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include "complex_math_functions.h"
#include "cy_syslib.h"
#include "cybsp.h"
#include "retarget_io_init.h"
#include <stdio.h>
#include <stdlib.h>
#include <float.h>
#include <sys/_intsup.h>
#include "mtb_hal.h"
#include "cybsp.h"
#include "retarget_io_init.h"
#include "xensiv_bgt60trxx_mtb.h"
#include "xensiv_bgt60trxx_platform.h"
#include "cy_scb_spi.h"
#include <math.h>

#include "core_cm55.h" /* or your device header that includes CMSIS Cortex-M55 */
#include "ifx_sensor_dsp.h"
#include "radar_settings.h"

void processing_init(struct radar_config radar_configs);
void process_radar(float32_t* radar_rx1, float32_t* radar_rx2_f32, float32_t* radar_rx3_f32, struct radar_config radar_configs);


#endif