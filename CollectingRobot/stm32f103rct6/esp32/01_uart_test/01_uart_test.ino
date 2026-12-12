/* ESP32 UART test for the C8T6 midterm firmware
 * Wiring: ESP32 GPIO17 (TX2) -> C8T6 PA3 (USART2_RX)
 *         ESP32 GPIO16 (RX2) -> C8T6 PA2 (USART2_TX)
 *         GND common, ESP32 powered by 5V
 *
 * Open Serial Monitor at 115200 to see every frame sent.
 * Put the car on blocks for the first run.
 */

HardwareSerial CarSerial(2);

static void sendFrame(const char *frame)
{
    CarSerial.print(frame);
    Serial.println(frame);
}

void setup()
{
    Serial.begin(115200);
    CarSerial.begin(115200, SERIAL_8N1, 16, 17);   /* RX=16, TX=17 */
    delay(500);
    Serial.println("ESP32 UART test -> C8T6 USART2");
    Serial.println("Put the car on blocks first.");
}

void loop()
{
    sendFrame("$C,0.4,0,0,90#");      /* forward */
    delay(2000);
    sendFrame("$C,0,0,0,90#");
    delay(1000);

    sendFrame("$C,-0.4,0,0,90#");     /* backward */
    delay(2000);
    sendFrame("$C,0,0,0,90#");
    delay(1000);

    sendFrame("$C,0,-0.4,0,90#");     /* strafe left */
    delay(1500);
    sendFrame("$C,0,0.4,0,90#");      /* strafe right */
    delay(1500);

    sendFrame("$C,0,0,0.4,90#");      /* spin left */
    delay(1500);
    sendFrame("$C,0,0,-0.4,90#");     /* spin right */
    delay(1500);

    sendFrame("$C,0,0,0,90#");
    delay(1000);

    sendFrame("$S,0,90,180,45#");     /* four servos */
    delay(2500);
    sendFrame("$S,90,90,90,90#");
    delay(2500);
}
