#include <atomic>
#include <signal.h>
#include "../include/common.hpp"     //公共类方法文件
#include "../include/detection.hpp"  //百度Paddle框架移动端部署
#include "../include/uart.hpp"       //串口通信驱动
#include "detection/bridge.cpp"      //AI检测：坡道区
#include "detection/catering.cpp"      //AI检测：餐饮区
#include "detection/layby.cpp"      //AI检测：临时停车区
#include "detection/charge.cpp"      //AI检测：充电停车区
#include "detection/obstacle.cpp"      //AI检测：障碍区
#include "motion.cpp"                //智能车运动控制类
#include "keyboard.cpp"                //按键类
#include "preprocess.cpp"            //图像预处理类
#include "recognition/tracking.cpp"  //赛道识别基础类
#include "recognition/ring.cpp"
#include "recognition/cross.cpp"
#include "mapping.cpp"
#include "detection/crosswalk.cpp"
#include <iostream>
#include <opencv2/highgui.hpp> //OpenCV终端部署
#include <opencv2/opencv.hpp>  //OpenCV终端部署
#include <unistd.h>
#include <stdio.h>
#include <thread>
#include <mutex>
#include <chrono>

using namespace std;
using namespace cv;

std::thread Key_thread;
std::thread AI_Consumer;
std::thread task_producer;
std::thread task_consumer;

 // 初始化参数
 Mat img,imgCorrect,binary_img;
std::atomic<bool> Stop_flag{false};
bool frame_print = false;
Preprocess preprocess;
Motion motion;            // 运动控制类
Track cartrack;           // 赛道识别类
KeyBoard carkey;
Ring ring;
Cross cross;
StopArea stopArea;        // 停车区识别与路径规划类
Bridge bridge;
Catering catering;
Layby layby;
Charge charge;          // 充电停车场检测类
Obstacle obstacle;
shared_ptr<Uart> uart = make_shared<Uart>("/dev/ttyUSB0"); // 初始化串口驱动
VideoCapture capture;                   // Opencv相机类
VideoWriter vw;
// One complete detection snapshot per tracking iteration.
std::vector<PredictResult> latest_results;
std::mutex results_mutex;
//AI消费者
bool AIConsumer(Factory<TaskData> & img) {
   //目标检测类(AI模型文件)
    shared_ptr<Detection> detection = make_shared<Detection>(motion.params.model);
    detection->score = motion.params.score; // AI检测置信度

	  while (true) {
      // auto time_start = std::chrono::steady_clock::now();
		TaskData dst;
		img.consume(dst);
		detection->inference(dst.img);
		{
            std::lock_guard<std::mutex> guard(results_mutex);
            latest_results = detection->results;
        }
    // auto time_end = std::chrono::steady_clock::now();
		// auto t = std::chrono::duration<double, std::milli>(time_end - time_start).count();
		// std::cout << (int)t << "ms" << std::endl;
	}
  return true;
}
//产图
bool producer(Factory<TaskData> & img,Factory<TaskData> & img1) {

    cv::Size origSize(320, 240);  // 原始图像尺寸（需与摄像头分辨率一致）
    cv::Size dstSize(320, 240);   // 鸟瞰图尺寸
    Mapping map(origSize,dstSize);

    if (motion.params.debug)
        capture = VideoCapture(motion.params.video); // 打开本地视频
    else
        capture = VideoCapture("/dev/video0"); // 打开摄像头
    if (!capture.isOpened()) {               //检查摄像头是否正常打开
        printf("can not open video device!!!\n");
        return 0;
    }

    capture.set(CAP_PROP_FRAME_WIDTH, COLSIMAGE);  // 设置图像分辨率
    capture.set(CAP_PROP_FRAME_HEIGHT, ROWSIMAGE); // 设置图像分辨率
    capture.set(CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M','J','P','G'));  // 设置摄像头缓冲通道
    capture.set(CAP_PROP_BUFFERSIZE, 3); // 设置缓冲区大小为3
    capture.set(CAP_PROP_FPS, 100);                 // 设置帧率

	while (true) {
		TaskData src;
		if (!capture.read(src.img)) continue;
        src.img = preprocess.correction(src.img);
		    img.produce(src);
        img1.produce(src);
	}
  return true;
}

void thread_func_key() //多线程调用的函数
{
    while(1){
      carkey.key();
      if(carkey.ch==' ')//防止中线无法拟合时数组越界
      {
        Stop_flag = true;
      }
    }
}

bool consumer(Factory<TaskData> & img) {
        while (true) {
          //  auto time_start = std::chrono::steady_clock::now();
        TaskData src;
        Mat show_img;
        img.consume(src);
        if (src.img.empty()) continue;
        std::vector<PredictResult> predict_result;
        {
            std::lock_guard<std::mutex> guard(results_mutex);
            predict_result = latest_results;
        }

        show_img =  src.img.clone();

        cartrack.imgprocess(src.img);
        //[03] 赛道搜线
        cartrack.Track_line();
        //[03] 寻找角点
        cartrack.find_corners();
        //赛道类型初始化
        track_info_init();
        //[04]根据赛道斜率累计执行（直道、弯道等非元素赛道）决策判断
        cartrack.makeDecision(cartrack.lefts_ipm,cartrack.rights_ipm) ;
        /*******************************小车各区域识别******************************************** */
        //[05] 停车区检测
        if (motion.params.parkingEnable && stopArea.process(predict_result))  //停车区无路径规划，只需要调节参数即可
        {
          track_info.maintype = "parking";
          if (stopArea.countExit > 7 && Stop_flag == false ) //计数越多，停车需要时间越久，需要调试
          {
              uart->buzzerSound(uart->BUZZER_OK); // 祖传提示音效
              cout<<"识别到斑马线停车"<<endl;
              Stop_flag = true;
          }
        }
        //[06] 充电停车场检测
        else if (motion.params.chargeEnable && charge.process(&cartrack,predict_result))
        {
            track_info.maintype = "charge";
            if(charge.startTurning == true)
            {
            if(charge.BatteryLeft)
                cartrack.track_error = 15;
            else
                cartrack.track_error = -15;
            }
            static bool IMU_garage = true;
            if(IMU_garage && charge.startTurning)
            {
              uart->IMU_Yaw_Start();
              IMU_garage = false;
            }
            if(uart->IMU_garage_state == 1)
            {
              uart->IMU_garage_state = 0 ;
              charge.Battery_stopEnable = true;
              cout<<"stop"<<endl;
            }
            else if(uart->IMU_garage_state == 2 )
            {
            charge.step = charge. ChargeStep::finish;
            charge.startTurning = false;
            uart->IMU_garage_state = 0 ;
            charge.Battery_trackout = false;
            IMU_garage = true;
            }
            if(charge.BatteryLeft)
            {
            cartrack.use_left_for_center = false;
            cartrack.use_right_for_center = true;
            }
            else if(!charge.BatteryLeft)
            {
            cartrack.use_right_for_center = false;
            cartrack.use_left_for_center = true;
            }
        }
        //[07] 坡道区检测
        else if (motion.params.bridgeEnable && bridge.process(predict_result))
        {
            track_info.maintype = "bridge";
            static bool IMU_bridge = true;
            if(IMU_bridge == true)
            {
            uart->IMU_Pitch_Start();
            IMU_bridge = false;
            }
            if(uart->IMU_state == 3 )
            {
            uart->IMU_state = 0 ;
            bridge.step = bridge.Step::finish;
            IMU_bridge = true;
            }
        }
        //[08] 快餐店检测
        else if (motion.params.caterEnable && catering.process(&cartrack,predict_result))
        {
            track_info.maintype = "cater";

        }
        //[09] 临时停车区检测
        else if (motion.params.laybyEnable && layby.process(&cartrack,predict_result))
        {
            track_info.maintype = "laby";
            if(layby.leftEnable)
            {
            cartrack.use_right_for_center = false;
            cartrack.use_left_for_center = true;
            }
            else
            {
            cartrack.use_left_for_center = false;
            cartrack.use_right_for_center = true;
            }
        }
        //[10] 环岛寻找及处理
        else if(motion.params.ringEnable  && ring.ring_recognise(&cartrack))
        {
          track_info.maintype = ring.tell_ring_type();          //圆环类型
          track_info.subtype = ring.tell_ring_step();           //圆环状态
          ring.ring_deal(&cartrack);                     //各个状态的圆环处理
        }
        //[11] 十字寻找及处理
        else if(motion.params.crossEnable  && cross.cross_recognise(&cartrack))
        {
          track_info.maintype = "cross";
          track_info.subtype = cross.tell_cross_step();
          cross.cross_deal(&cartrack);
        }
        //[10] 障碍/行人检测
        else if(motion.params.obstacleEnable && obstacle.process(&cartrack,predict_result))
        {
            track_info.maintype = "obstacle";
            cartrack.transformToIPM(cartrack.lefts, cartrack.rights,cartrack.lefts_ipm,cartrack.rights_ipm);
            cartrack.SingleSide_processed(cartrack.lefts_ipm, cartrack.lefts_ipm_processed, cartrack.rights_ipm, cartrack.rights_ipm_processed); //边线处理（三角滤波 等距采样）
        }
        else//[12] 普通赛道
        {
          track_info.maintype = "base";
        }
        //[13]通过决策生成中线
        if(my_equal(track_info.subtype,"CROSS_IN"))
        {
        cartrack.generateIPMCenterLine(cartrack.left_ipm_supplement,cartrack.right_ipm_supplement,cartrack.avgWidth);
        }
        //在临时停车区，推赛道半宽的1/3
        else if(my_equal(track_info.maintype,"laby"))
        {
        cartrack.generateIPMCenterLine(cartrack.lefts_ipm_processed,cartrack.rights_ipm_processed,cartrack.avgWidth*0.45);
        }
        //在坡道，不推线，而是左右边线拟合，拟合的是近线
        else if(my_equal(track_info.maintype,"bridge"))
        {
        cartrack.bridge_generateCenter(cartrack.lefts_ipm_processed,cartrack.rights_ipm_processed);
        }
        //车库写死，不拟合中线
        else if(!charge.startTurning)
        {
        cartrack.generateIPMCenterLine(cartrack.lefts_ipm_processed,cartrack.rights_ipm_processed,cartrack.avgWidth);
        }

        //根据中线计算出误差（车库不计算）
        if(!charge.startTurning)
        {
        cartrack.cal_error();
        }
        //[07]小车出界
        if(cartrack.lefts.empty()&&cartrack.rights.empty()&&!charge.startTurning)//防止中线无法拟合时数组越界
        {
            cout<<"出界"<<endl;
            Stop_flag = true;
        }
        //[14] 车辆运动控制(速度+方向)
        if (!motion.params.debug) // 非调试模式下
        {
            motion.SpeedController_Scene(); //场景控制速度
            // cout<<motion.motorSpeed<<endl;
            if(charge.Battery_trackout)
            {
            motion.motorSpeed = -motion.motorSpeed;
            }
            if(Stop_flag||catering.cater_stopEnable||layby.layby_stopEnable||charge.Battery_stopEnable) //停车模式
            {
            uart->carControl(0, cartrack.track_error);
            }
            else
            {
            uart->carControl(motion.motorSpeed,cartrack.track_error);  //串口发送数据
            }
        }
        if (motion.params.saveImg && !motion.params.debug) // 存储矫正图像
        savePicture(show_img);
        if(motion.params.show_image)
        {
          // line(image,Point((COLCOMMON/2)-1,ROWCOMMON-1),Point((COLCOMMON/2)-1,0),Scalar(0,0,0),3,CV_AA);
          cartrack.Show_image(show_img);
          // charge.drawImage(cartrack,imgCorrect);
          // imshow("smartcar",imgCorrect);
          int key = waitKey(1);
          if(key == 27)
          {
            int time_temp = 20;
            while(time_temp--)
            {
              waitKey(1);
            }
            destroyAllWindows();
            break;
          }
        }
    //     auto time_end = std::chrono::steady_clock::now();
		// auto t = std::chrono::duration<double, std::milli>(time_end - time_start).count();
		// std::cout << (int)t << "ms" << std::endl;

	}
  return true;
}

int main(int argc, char *argv[]) {

    motion.loadParams();                    //加载 config.json 中的场景使能与速度参数

  	Factory<TaskData> producer_img(1);
  	Factory<TaskData> ai_producer_img(1);
    std::thread task_producer(&producer, std::ref(producer_img),std::ref(ai_producer_img));

    std::thread AI_Consumer(&AIConsumer, std::ref(ai_producer_img));

    std::thread task_consumer(&consumer, std::ref(producer_img));
    Key_thread = std::thread(thread_func_key);

  int ret = uart->open();
    if (ret != 0) {
          printf("[Error] Uart Open failed!\n");
          return -1;
      }
    uart->startReceive(); // 启动数据接收子线程
  if (!motion.params.debug ) {

    printf("--------------[准备发车!]-------------------\n");
    while (ret < 3) // 启动提示（3 次，每次等待 200 ms）
    {
      uart->carControl(0, 0);   // 通信控制车辆停止运动
      ret++;
      uart->buzzerSound(uart->BUZZER_OK); // 祖传提示音效
      waitKey(200);
    }
  }
    Key_thread.join();
    task_producer.join();
    AI_Consumer.join();
    task_consumer.join();
    return 0;
}
