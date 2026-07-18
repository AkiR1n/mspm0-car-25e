#ifndef FEATURE_CONFIG_H_
#define FEATURE_CONFIG_H_

/* These switches disable application behavior and task creation. SysConfig
 * still owns the associated pins until its peripheral/GPIO entry is removed. */
#define CAR_ENABLE_BMI088          1
#define CAR_ENABLE_LINE_SENSOR     1
#define CAR_ENABLE_OLED            1
#define CAR_ENABLE_WIRELESS_UART   1
#define CAR_ENABLE_BUTTONS         1
#define CAR_ENABLE_SIGNAL          1

#define CAR_CONSOLE_MIRROR_WIRELESS 1

#endif /* FEATURE_CONFIG_H_ */
