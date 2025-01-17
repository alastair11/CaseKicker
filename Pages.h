#ifndef Pages
#define Pages

struct Page{
  String name;
  void(*drawFn)(void);
  void(*executeFn)(void);
};

#endif // Pages
