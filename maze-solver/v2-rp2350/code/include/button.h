#ifndef BUTTON_H
#define BUTTON_H

void button_init();         // call in setup()
int button_pressed();       // returns 1 if Button 1 (Start) is pressed
int button1_pressed();      // Button 1 (Up / Start)
int button2_pressed();      // Button 2 (Select / OK)
int button3_pressed();      // Button 3 (Down / Back)

#endif