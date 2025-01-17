#ifndef BUTTON_ACTIONS
#define BUTTON_ACTIONS

class ButtonActions {
public:
  ButtonActions(void(*_shortPressFn)(void), void(*_longPressFn)(void)) {
    shortPressFn = _shortPressFn;
    longPressFn = _longPressFn;
  };

  void setup();
  void idle();
private:
  void(*shortPressFn)(void);
  void(*longPressFn)(void);
};

#endif // BUTTON_ACTIONS
