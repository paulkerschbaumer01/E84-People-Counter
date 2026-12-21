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


#define HM_X_MIN (-2.75f)
#define HM_X_MAX (2.75f)
#define HM_Y_MIN ( 0.0f)
#define HM_Y_MAX ( 11.0f)
/* Size of output heatmap 
 * Heatmap precision: 
 *    X: abs(HM_X_MIN - HM_X_MAX) / HM_NX = 0.25m per heatmap element
 *    Y: abs(HM_Y_MIN - HM_Y_MAX) / HM_NY = 0.25m per heatmap element
*/
#define HM_NX 22U
#define HM_NY 44U

// Max. range of data recording
//#define HM_X_MIN (-3.0f)
//#define HM_X_MAX ( 3.0f)
//#define HM_Y_MIN ( 0.0f)
//#define HM_Y_MAX ( 4.5f)
///* Size of output heatmap 
// * Heatmap precision: 
// *    X: abs(HM_X_MIN - HM_X_MAX) / HM_NX = 0.25m per heatmap element
// *    Y: abs(HM_Y_MIN - HM_Y_MAX) / HM_NY = 0.25m per heatmap element
//*/
//#define HM_NX 24U
//#define HM_NY 18U

#define HEATMAP_TIME_STEPS_MS   1500   // time in milliseconds for one output frame (radar data is accumulated between two frames)
#define HM_PRINT_THRESHOLD      2U * HEATMAP_TIME_STEPS_MS


void processing_init(struct radar_config radar_configs);
void process_radar(float32_t* radar_rx1, float32_t* radar_rx2_f32, float32_t* radar_rx3_f32, struct radar_config radar_configs);


#endif