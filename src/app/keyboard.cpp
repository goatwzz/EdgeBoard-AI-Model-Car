#include <stdio.h>
#include <unistd.h>
#include <termios.h>
using namespace std;
class KeyBoard{
    public:
    struct termios orig_termios;
    int ch;

    void key(){
	    // 保存原始的终端设置
	    tcgetattr(STDIN_FILENO, &orig_termios);

	    // 设置新的终端设置
	    struct termios new_termios = orig_termios;
	    new_termios.c_lflag &= ~(ICANON | ECHO);
	    new_termios.c_cc[VTIME] = 0;
	    new_termios.c_cc[VMIN] = 1;
	    tcsetattr(STDIN_FILENO, TCSANOW, &new_termios);

	    // 检测按键
	    ch = getchar();

	    // 恢复原始的终端设置
	    tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios);
	    printf("\nYou pressed: %c\n", ch);
	    printf("\nstate:%d\n",ch=='A');
	}

    private:

};
