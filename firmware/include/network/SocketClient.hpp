#ifndef __SOCKETCLIENT_HPP__
#define __SOCKETCLIENT_HPP__

/** @brief Wi-Fi と TCP を管理する FreeRTOS 通信タスク。 */
class SocketClient {
 public:
  /** @brief ネットワーク処理を制御ループと並行して開始する。 */
  bool Begin();

 private:
  /** @brief 再接続とコマンド・監視メッセージを処理する。 */
  static void Task(void* user);
};

#endif
