# Настройка среды разработки

## Windows (основная машина)

### ESP-IDF v6.1.1

1. Установить [Espressif IDE](https://dl.espressif.com/dl/esp-idf/) или ESP-IDF Tools Installer — выбрать **v6.1.1**.
2. Клонировать репозиторий:
   ```
   git clone https://github.com/J2GIS/esp32-rc-car.git
   ```
3. Подключить ESP32-C3 по USB. Порт появится как **USB-Serial/JTAG** (например COM6).

### Сборка и прошивка

Из PowerShell с настроенным окружением ESP-IDF:
```powershell
cd firmware
idf.py set-target esp32c3
idf.py build
idf.py -p COM6 flash monitor
```

После прошивки **обязательно отключить и подключить USB** (полный power cycle) — иначе радио может не инициализироваться.

### USB-конфигуратор

```powershell
cd tools
pip install pyserial websockets
python configurator.py COM6
```

Открыть http://localhost:8080/configurator.html в браузере.

## Git

- Концы строк нормализует `.gitattributes`, поэтому работать с Windows и macOS безопасно.
- В публичном репозитории коммиты лучше подписывать GitHub noreply-адресом:
  ```
  git config user.email "9676783+J2GIS@users.noreply.github.com"
  ```
