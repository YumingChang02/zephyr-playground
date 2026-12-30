#ifndef SWITCH_INPUT_H_
#define SWITCH_INPUT_H_

enum switch_event {
	SWITCH_EVT_LEFT = 0,
	SWITCH_EVT_RIGHT,
	SWITCH_EVT_PUSH_SHORT,
	SWITCH_EVT_PUSH_LONG,
};

typedef void (*switch_event_cb_t)(enum switch_event evt);

/**
 * @brief Initialize 3-way switch GPIOs of the wheel with debounce & repeat.
 */
int switch_input_init(switch_event_cb_t cb);

struct k_work;
/**
 * @brief Run slow user-interface work (LCD, flash) below the radio.
 */
void switch_input_submit(struct k_work *work);

#endif /* SWITCH_INPUT_H_ */
