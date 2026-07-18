#ifndef CONTROL_WRAP_MATH_H_
#define CONTROL_WRAP_MATH_H_

#include <stdint.h>

int32_t WrapMath_CounterDeltaU32(uint32_t current, uint32_t previous);
uint32_t WrapMath_ElapsedU32(uint32_t now, uint32_t previous);

#endif /* CONTROL_WRAP_MATH_H_ */
