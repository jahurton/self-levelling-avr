/*
GPIO.h
 *
 * Created: 05/12/2026 19:17:42
 *  Author: JAHurton
 */ 


#ifndef GPIO_H
#define GPIO_H

/* Configure PB5 (LED0) as a digital output */
void led0_init(void);

/* Toggle the state of PB5 (LED0) */
void led0_toggle(void);

#endif /* GPIO_H */