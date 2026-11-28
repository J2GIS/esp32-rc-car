# Настройка среды разработки

## Windows (основная машина)

1. Установить [Git for Windows](https://git-scm.com/download/win) и [VS Code](https://code.visualstudio.com/).
2. В VS Code поставить расширение **ESP-IDF** (Espressif Systems).
3. `F1` → `ESP-IDF: Configure ESP-IDF Extension` → **Express** → выбрать последний стабильный **v5.x**. Мастер сам скачает ESP-IDF, тулчейн, Python и драйверы.
4. Подключить ESP32-S3 по USB. Для прошивки и логов использовать порт **USB** (встроенный USB-Serial/JTAG), а не **COM/UART**. Если порт не появился, поставить драйвер CH340/CP210x для порта UART.
5. Клонировать репозиторий:
   ```
   git clone https://github.com/J2GIS/esp32-rc-tank.git
   ```
6. В VS Code: `ESP-IDF: Set Espressif Device Target` → `esp32s3`, затем `Build`, `Flash`, `Monitor`.

Из терминала: в меню Пуск открыть **ESP-IDF 5.x CMD** и выполнить:
```
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

## macOS

```
brew install cmake ninja dfu-util ccache
```
Дальше то же расширение ESP-IDF в VS Code (Express), либо вручную по [официальной инструкции](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/).

## Git

- Концы строк нормализует `.gitattributes`, поэтому работать с Windows и macOS безопасно.
- В публичном репозитории коммиты лучше подписывать GitHub noreply-адресом:
  ```
  git config user.email "9676783+J2GIS@users.noreply.github.com"
  ```
