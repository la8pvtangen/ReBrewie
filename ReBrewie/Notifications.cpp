#include "Notifications.h"

char brewieMessage[4][5];      // Standard message buffer to report commands to Olimex
uint8_t notificationCount = 0;         // Count variable if multiple messages arise
bool notificationsEnabled = false;
bool errorNotification = false;

bool AddNotification(const char* message) {
  if (!message || (message[0] != 'P' && message[0] != 'E')) return false;
  for (uint8_t i = 1; i < 4; ++i) {
    if (message[i] < '0' || message[i] > '9') return false;
  }
  if (message[4] != 0) return false;
  bool added = false;

  if (message[0] == 'P' && notificationCount < 4) {
    memcpy(brewieMessage[notificationCount], message, 5);
    notificationCount++;
    added = true;
  } else if (notificationCount < 3 && notificationsEnabled) {
    memcpy(brewieMessage[notificationCount], message, 5);
    notificationCount++;
    added = true;
    errorNotification = true;
  }
  return added;
}

void ClearNotifications() {
  notificationCount = 0;
}

void EnableNotifications(bool enable) {
  notificationsEnabled = enable;
}

