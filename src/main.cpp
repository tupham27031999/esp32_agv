#include <Arduino.h>
#include <string>
#include <Preferences.h>
#include <Preferences.h>
Preferences prefs;

// --- Chế độ DEBUG ---
// Đặt là 1 để bật Serial.print cho việc gỡ lỗi, đặt là 0 để tắt.
#define DEBUG 0

// IN6 == 0 ha
// IN7 == 0 nang
// IN 1 == stop
// IN8 arlam
// IN3 start
// IN2 reset
// IN5 IN4 == antoan
// out2 - nang ha (nang - out2 = 0, ha out_2 = 1)
// out1 - start nang ha
// out3 - clear alam
// out5 - open loa

// ===================== BIẾN TOÀN CỤC =====================
// Giữ giá trị qua soft reset nhờ RTC memory

// --- Hằng số cấu hình ---
const int NUM_INPUTS = 12;

// Mảng các ngưỡng cho từng chân input analog. Bạn có thể chỉnh sửa từng giá trị ở đây.
const int ANALOG_INPUT_THRESHOLDS[NUM_INPUTS] = {
    3100, // Ngưỡng cho IN1 (Pin 36)
    3100, // Ngưỡng cho IN2 (Pin 39)
    3100, // Ngưỡng cho IN3 (Pin 34)
    3100, // Ngưỡng cho IN4 (Pin 35)
    3100, // Ngưỡng cho IN5 (Pin 32)
    3100, // Ngưỡng cho IN6 (Pin 33)
    3100, // Ngưỡng cho IN7 (Pin 25)
    3100, // Ngưỡng cho IN8 (Pin 26)
    0,    // IN9 (Pin 27) không dùng analog, giá trị này sẽ được bỏ qua
    3100, // Ngưỡng cho IN10 (Pin 14)
    3100, // Ngưỡng cho IN11 (Pin 12)
    3100  // Ngưỡng cho IN12 (Pin 13)
};

// --- Mảng quản lý chân Input ---
const int INPUT_PINS[NUM_INPUTS] = {
    36, 39, 34, 35, 32, 33, 25, 26, 27, 14, 12, 13
}; // D1 -> D12
int inputs[NUM_INPUTS] = {0}; // Mảng lưu trạng thái các input (in_1 -> in_12)
int prev_inputs[NUM_INPUTS] = {0}; // Mảng lưu trạng thái trước đó của các input

// --- Định danh cho các input để code dễ đọc hơn ---
#define in_1 inputs[0]
#define in_2 inputs[1]
#define in_3 inputs[2]
#define in_4 inputs[3]
#define in_5 inputs[4]
#define in_6 inputs[5]
#define in_7 inputs[6]
#define in_8 inputs[7]
#define in_9 inputs[8]
#define in_10 inputs[9]
#define in_11 inputs[10]
#define in_12 inputs[11]

// --- State machine for OUT5 ---
unsigned long out5_state_change_time = 0;
const unsigned long OUT5_ACTIVE_DURATION = 2000; // 2 seconds
const unsigned long OUT5_COOLDOWN_DURATION = 5000; // 5 seconds
enum Out5State {
  S5_IDLE,
  S5_ACTIVE,
  S5_COOLDOWN
};
Out5State out5_state = S5_IDLE;
// -----------------------------------------

// --- Chân Output ---
const int OUTPUTPin_OUT8 =23 ; //
const int OUTPUTPin_OUT7 =22 ; //
const int OUTPUTPin_OUT6 =21 ; // 
const int OUTPUTPin_OUT5 =19 ; // 
const int OUTPUTPin_OUT4 =18 ; // 
const int OUTPUTPin_OUT3 =5  ; // 
const int OUTPUTPin_OUT2 =4  ; // 
const int OUTPUTPin_OUT1 =15 ; // 

// --- Biến trạng thái Output ---
int out_1,out_2,out_3,out_4,out_5,out_6,out_7,out_8;
unsigned int last_sent_data = 0; // Lưu trạng thái input đã gửi lần cuối

String data_load = "1230";

int reset_data = 1;
bool status_reply_pending = false; // Cờ báo hiệu có tin nhắn trạng thái đang chờ ACK
String pending_status_str = "";    // Chuỗi trạng thái đang chờ ACK
unsigned long last_reply_time = 0; // Thời điểm gửi tin nhắn gần nhất
const unsigned long REPLY_INTERVAL = 1000; // Khoảng cách giữa các lần gửi lại (ms)
int check_time_24v = 0;
const long off24vTimeout = 10000; // 10 giây

// --- Biến cho logic an toàn và reset ---
int dung_hoat_dong = 0;
int dung_hoat_dong_py_sent = 0;
bool reset_button_pressed = false;
bool mismatch_dung_hoat_dong = false; // Cờ báo trạng thái không khớp

// --- Biến cho logic nâng/hạ ---
String nang_ha = ""; // "nang" or "ha"

// --- Biến cho logic bật/tắt đèn - out8 on/off ---
String bat_tat_den = ""; // "bat" or "tat"

// --- Biến cho logic Input 9 ---
int check_on = 0;
int check_off = 0;
int load_time_off = 0;
unsigned long input9HighMillis = 0;
uint64_t off_timer_end_time = 0; // Sử dụng uint64_t để lưu thời điểm kết thúc (micro giây)
bool input9IsHigh = false;
bool stateChanged = false; // Theo dõi trạng thái đã chuyển đổi

int loai_bo_phanh_xe = 0;

// ===================== KHAI BÁO HÀM =====================
void read_serial_commands();
void read_all_inputs();
void update_safety_logic();
void update_main_outputs();
void trigger_status_reply();
void manage_status_reply();

void setup() {
  // Khởi tạo Preferences để lưu/đọc trạng thái
  prefs.begin("app_state", false); // false = read/write mode
  // Khôi phục trạng thái timer từ bộ nhớ flash nếu có
  off_timer_end_time = prefs.getULong64("off_timer_end", 0);

  // Nếu không phải lần đầu (tức là reset nóng), các biến RTC sẽ được giữ nguyên giá trị.

  // put your setup code here, to run once:
  Serial.begin(115200);
  
  // Cấu hình các chân Input
  for (int i = 0; i < NUM_INPUTS; i++) {
    pinMode(INPUT_PINS[i], INPUT_PULLDOWN);
  }

  // Cấu hình các chân Output
  pinMode(OUTPUTPin_OUT1 ,OUTPUT);  
  pinMode(OUTPUTPin_OUT2 ,OUTPUT);  
  pinMode(OUTPUTPin_OUT3 ,OUTPUT);
  pinMode(OUTPUTPin_OUT5 ,OUTPUT);  
  pinMode(OUTPUTPin_OUT6 ,OUTPUT);  
  pinMode(OUTPUTPin_OUT7 ,OUTPUT);  
  pinMode(OUTPUTPin_OUT8 ,OUTPUT); 
}

void handle_nang_ha() {
  // Logic cho việc nâng (nang)
  if (nang_ha == "nang") {
    // Bắt đầu nâng: out_1 (start) = 1, out_2 (direction) = 0
    #if DEBUG
      Serial.println("[DEBUG] State: NANG");
    #endif
    out_1 = 1;
    out_2 = 0;
    // Nếu cảm biến hành trình trên (IN7) báo đã tới nơi (IN7 == 0)
    if (in_7 == 0) {
      out_1 = 0; // Dừng lại
      nang_ha = ""; // Xóa lệnh để không chạy lại ở vòng lặp sau
      #if DEBUG
        Serial.println("[DEBUG] NANG limit reached (IN7=0). Stopping.");
      #endif
    }
  } 
  // Logic cho việc hạ (ha)
  else if (nang_ha == "ha") {
    // Bắt đầu hạ: out_1 (start) = 1, out_2 (direction) = 1
    out_1 = 1;
    out_2 = 1;
    #if DEBUG
      Serial.println("[DEBUG] State: HA");
    #endif
    // Nếu cảm biến hành trình dưới (IN6) báo đã tới nơi (IN6 == 0)
    if (in_6 == 0) {
      out_1 = 0; // Dừng lại
      nang_ha = ""; // Xóa lệnh để không chạy lại ở vòng lặp sau
      #if DEBUG
        Serial.println("[DEBUG] HA limit reached (IN6=0). Stopping.");
      #endif
    }
  }
}

void read_serial_commands() {
  if(Serial.available() > 0){
    String data = Serial.readStringUntil('\n');
    data.trim(); // Loại bỏ các ký tự khoảng trắng và ký tự điều khiển như '\r' ở đầu và cuối chuỗi
    #if DEBUG
      Serial.print("[DEBUG] Received Serial: "); Serial.println(data);
    #endif
    
    // Chỉ xử lý ACK, không kích hoạt gửi lại trạng thái
    if (data.startsWith("reply#")) {
      String ack_payload = data.substring(6); // Lấy chuỗi sau "reply#"
      // Nếu ACK nhận được khớp với tin nhắn đang chờ, ngừng gửi lại
      if (status_reply_pending && ack_payload == pending_status_str) {
        status_reply_pending = false;
        pending_status_str = ""; // Xóa tin nhắn đang chờ
        #if DEBUG
          Serial.println("[DEBUG] ACK received. Stopping status reply.");
        #endif
      }
    } else { // Nếu không phải là ACK, đó là một lệnh mới -> kích hoạt gửi phản hồi
      trigger_status_reply();

      // SỬA LỖI: Kiểm tra và cập nhật dung_hoat_dong_py_sent cho TẤT CẢ các lệnh
      if (data.indexOf("dung_hoat_dong_1") != -1) {
        dung_hoat_dong_py_sent = 1;
      } else if (data.indexOf("dung_hoat_dong_0") != -1) {
        dung_hoat_dong_py_sent = 0;
      }

      if (data.startsWith("data#")) {
        // Trích xuất phần chuỗi sau ký tự '#' đầu tiên
        int poundIndex = data.indexOf('#');
        if (poundIndex != -1) {
          String numberStr = data.substring(poundIndex + 1);
          int numericValue = numberStr.toInt(); // Chuyển chuỗi số thành số nguyên, ví dụ 385
          #if DEBUG
            Serial.print("[DEBUG] Parsed numericValue from 'data#': "); Serial.println(numericValue);
          #endif

          data_load = "data#" + String(numericValue); // Cập nhật data_load với giá trị số thực

          // Gán giá trị bit, sử dụng toán tử bitwise để hiệu quả hơn
          out_1 = (numericValue >> 0) & 1;
          out_2 = (numericValue >> 1) & 1;
          out_3 = (numericValue >> 2) & 1;
          out_4 = (numericValue >> 3) & 1;
          out_5 = (numericValue >> 4) & 1;
          out_6 = (numericValue >> 5) & 1;
          out_7 = (numericValue >> 6) & 1;
          out_8 = (numericValue >> 7) & 1;

        } else {
          // Xử lý trường hợp không tìm thấy '#'
          data_load = "data#000";
        }
      }
      else if (data.startsWith("off_24v#")) {
        data_load = "off_24v#0";
        // Tính và lưu thời điểm kết thúc (hiện tại + 5 giây)
        off_timer_end_time = esp_timer_get_time() + 5000000ULL; // 5,000,000 microseconds
        prefs.putULong64("off_timer_end", off_timer_end_time);
      }
      else if (data.startsWith("nang_ha#")) {
        int firstPound = data.indexOf('#');
        int secondPound = data.indexOf('#', firstPound + 1);
        if (secondPound != -1) {
          String command = data.substring(firstPound + 1, secondPound);
          #if DEBUG
            Serial.print("[DEBUG] Parsed command from 'nang_ha#': "); Serial.println(command);
          #endif
          if (command == "nang" || command == "ha") {
            nang_ha = command; // Gán lệnh "nang" hoặc "ha" vào biến trạng thái
            // Sử dụng ':' làm dấu phân cách ngay từ đầu để nhất quán
            if (command == "nang") {
              data_load = "nang_ha:nang";
            } else if (command == "ha") {
              data_load = "nang_ha:ha";
            }
          }
        }
      }
      else if (data.startsWith("bat_tat_den#")) {
        int firstPound = data.indexOf('#');
        int secondPound = data.indexOf('#', firstPound + 1);
        if (secondPound != -1) {
          String command = data.substring(firstPound + 1, secondPound);
          if (command == "bat" || command == "tat") {
            bat_tat_den = command;
            data_load = "bat_tat_den:" + command;
          }
        }
      }
      else if (data.startsWith("loai_bo_phanh_xe#")) {
        int firstPound = data.indexOf('#');
        int secondPound = data.indexOf('#', firstPound + 1);
        if (secondPound != -1) {
          String valueStr = data.substring(firstPound + 1, secondPound);
          if (valueStr == "1") {
            loai_bo_phanh_xe = 1;
            data_load = "loai_bo_phanh_xe:1";
          }
        }
      }
    }
  }
}

void read_all_inputs() {
  // Đọc tất cả các chân input analog và chuyển thành tín hiệu digital (0 hoặc 1)
  // (Trừ chân D9 được xử lý riêng biệt với digitalRead)
  for (int i = 0; i < NUM_INPUTS; i++) {
    if (i != 8) { // Bỏ qua in_9 (chân D9)
      inputs[i] = (analogRead(INPUT_PINS[i]) > ANALOG_INPUT_THRESHOLDS[i]);
    }
  }
  // Chân D9 (in_9) được đọc bằng digitalRead
  in_9 = digitalRead(INPUT_PINS[8]);
}

void update_safety_logic() {
  // Nếu nút stop (IN1) hoặc cảm biến an toàn (IN4, IN5) tác động
  if (in_1 == 0 || in_4 == 0 || in_5 == 0 || in_8 == 0) {
    if (dung_hoat_dong == 0) { // Chỉ in khi trạng thái thay đổi
      #if DEBUG
        Serial.printf("[DEBUG] Entering STOP state. Reason: IN1=%d, IN4=%d, IN5=%d, IN8=%d\n", in_1, in_4, in_5, in_8);
      #endif
      dung_hoat_dong = 1;
    }
    reset_button_pressed = false; // Hủy chuỗi reset nếu có lỗi an toàn
  }

  // Xử lý chuỗi reset: nhấn IN2 sau đó nhấn IN3
  if (in_2 == 1) {
    reset_button_pressed = true; // Ghi nhận nút reset đã được nhấn
  } else if (reset_button_pressed) {
    if (in_3 == 1) {
      #if DEBUG
        Serial.println("[DEBUG] Reset sequence complete. Resuming operation.");
      #endif
      dung_hoat_dong = 0; // Hoàn thành chuỗi, reset trạng thái dừng
      reset_button_pressed = false; // Reset chuỗi
    }
  }
}

void trigger_status_reply() {
  status_reply_pending = true; // Kích hoạt gửi phản hồi
  pending_status_str = "";     // Xóa tin nhắn cũ để buộc tạo tin nhắn mới
}

void manage_status_reply() {
  if (status_reply_pending) {
    // Nếu đây là lần đầu gửi cho trạng thái này, hãy tạo chuỗi trạng thái
    if (pending_status_str == "") {
      unsigned int sent_data = 0;
      // Gói tất cả trạng thái input vào một số nguyên để gửi đi
      for (int i = 0; i < NUM_INPUTS; i++) {
        if (inputs[i] == 1) {
          sent_data |= (1 << i);
        }
      }
      sent_data |= (1 << 12); // Bit 13 luôn là 1

      String check_sent_str = mismatch_dung_hoat_dong ? "#check_sent#0#0" : "#0#0";

      // Xây dựng chuỗi trạng thái với cấu trúc cố định
      String status_str = data_load + "#" + String(sent_data);
      if (dung_hoat_dong == 1) {
        status_str += "#dung_hoat_dong_1" + check_sent_str;
      } else {
        status_str += "#dung_hoat_dong_0" + check_sent_str;
      }

      pending_status_str = status_str; // Lưu lại tin nhắn đang chờ ACK
      last_sent_data = sent_data; // Cập nhật trạng thái đã gửi
      
      // Gửi ngay lập tức lần đầu tiên
      Serial.println(pending_status_str);
      last_reply_time = millis();
    } else if (millis() - last_reply_time >= REPLY_INTERVAL) {
      // Nếu đã có chuỗi chờ ACK, chỉ gửi lại sau khoảng thời gian REPLY_INTERVAL
      Serial.println(pending_status_str); 
      last_reply_time = millis();
    }
  }
}

void update_main_outputs() {
  // Mặc định tắt các output điều khiển động cơ
  out_1 = 0;
  out_2 = 0;
  out_3 = 0;
  out_4 = 0;
  // out_5 = 0; // dùng cho bật loa trên giao diện
  // out_6 = 0; chân dành cho dừng khẩn cấp
  out_7 = 0;
  // out_8 = 0; // dùng cho bận đèn mã apriltag
  
  if (dung_hoat_dong == 0) {
    // Chỉ xử lý logic khi hệ thống không bị dừng khẩn cấp
    
    // 1. Logic nâng/hạ
    // Nếu có lỗi (IN8=1) và hệ thống vừa được reset, bật out_3 để xóa lỗi
    if (in_8 == 0) {
      out_3 = 1;
    }

    // 2. Logic nâng/hạ
    handle_nang_ha();

    // 3. Logic bật/tắt đèn
    if (bat_tat_den == "bat") {
      out_8 = 1;
    } else if (bat_tat_den == "tat") {
      out_8 = 0;
    }


    // Điều khiển các chân output vật lý dựa trên trạng thái các biến out_x
    digitalWrite(OUTPUTPin_OUT1, out_1);
    digitalWrite(OUTPUTPin_OUT2, out_2);
    digitalWrite(OUTPUTPin_OUT3, out_3);
    digitalWrite(OUTPUTPin_OUT4, out_4);
    digitalWrite(OUTPUTPin_OUT5, out_5);
    // digitalWrite(OUTPUTPin_OUT6, out_6);
    digitalWrite(OUTPUTPin_OUT7, out_7);
    digitalWrite(OUTPUTPin_OUT8, out_8);
    if (loai_bo_phanh_xe == 1){
      digitalWrite(OUTPUTPin_OUT6, LOW); // bỏ phanh xe
      loai_bo_phanh_xe = 0;
    }
    
  } else {
    // Nếu có lệnh dừng, đảm bảo động cơ không chạy
    nang_ha = ""; // Hủy lệnh nâng/hạ
    digitalWrite(OUTPUTPin_OUT1, LOW); // Tắt ngay lập tức
    digitalWrite(OUTPUTPin_OUT2, LOW);
    digitalWrite(OUTPUTPin_OUT3, LOW);
    digitalWrite(OUTPUTPin_OUT4, LOW);
    digitalWrite(OUTPUTPin_OUT5, LOW);
    // digitalWrite(OUTPUTPin_OUT6, LOW);
    digitalWrite(OUTPUTPin_OUT7, LOW);
    digitalWrite(OUTPUTPin_OUT8, LOW);

    digitalWrite(OUTPUTPin_OUT6, HIGH); // phanh xe
  }
}

void loop(){
  // 1. Đọc các lệnh từ Serial
  read_serial_commands();

  // 2. Đọc trạng thái tất cả các chân input
  read_all_inputs();

  // Tính toán giá trị sent_data hiện tại từ các input
  unsigned int current_sent_data = 0;
  for (int i = 0; i < NUM_INPUTS; i++) {
    if (inputs[i] == 1) {
      current_sent_data |= (1 << i);
    }
  }
  current_sent_data |= (1 << 12); // Bit 13 luôn là 1

  // 3. Cập nhật logic an toàn (dừng khẩn cấp, reset)
  update_safety_logic();

  // Kiểm tra sự không khớp giữa trạng thái thực tế và trạng thái từ python
  mismatch_dung_hoat_dong = (dung_hoat_dong_py_sent != dung_hoat_dong);

  if ((current_sent_data != last_sent_data) || mismatch_dung_hoat_dong) {
    trigger_status_reply(); // Kích hoạt gửi phản hồi nếu có thay đổi trạng thái vật lý
  }

  // 4. Cập nhật trạng thái các output chính (động cơ, loa, ...)
  update_main_outputs();

  // 5. Gửi phản hồi về máy tính nếu cần
  manage_status_reply();
  // digitalWrite(OUTPUTPin_OUT1, HIGH);

  #if DEBUG
    // In trạng thái các input/output quan trọng mỗi vòng lặp
    Serial.printf("[DEBUG] LoopEnd: IN6=%d, IN7=%d | nang_ha='%s' | dung_hoat_dong=%d | OUT1=%d, OUT2=%d\n", in_6, in_7, nang_ha.c_str(), dung_hoat_dong, digitalRead(OUTPUTPin_OUT1), digitalRead(OUTPUTPin_OUT2));
  #endif
  delay(20);
}