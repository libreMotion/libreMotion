{
  slug = "luba3-awd";
  displayName = "Mammotion LUBA 3 AWD (1500 / 3000 / 5000 / 10000 Tri-Fusion)";
  soc = "horizon-x5";
  bspId = "LB2PLX5Bsp";
  middlewareId = "LB2PLX5MidWare";
  internalCodes = [
    "HM442"
    "VA"
    "LB2PLX5"
  ];
  productKeys = [
    "uY54W5rM8YH"
    "a1Ce85210Be"
    "a1BBOJnnjb9"
  ];
  chassisMcu = "STM32H562";
  kernelVersion = "6.1.83";
  bootFormat = "fit-lz4";
  rootDevice = "/dev/root";
  maxBootBytes = 134217728;
  maxSystemBytes = 536870912;
  maxHbreBytes = 268435456;
  maxAppBytes = 2147483648;
  mcuDataUart = "/dev/ttyS2";
  mcuLogUart = "/dev/ttyS3";
  mcuBaud = 1152000;
  eth0Address = "169.199.1.10/24";
  ptp4lEnabled = true;
  lidarStack = [
    "mid360"
    "ak1"
    "rex96"
  ];
  gpio = {
    usbHub = 402;
    rs485Enable = 424;
    speakerEnable = 425;
    lidarPower = 400;
    hubPower = 399;
    wifiPower = 499;
  };
}
