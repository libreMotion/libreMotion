{
  slug = "luba2-awd-x3";
  displayName = "Mammotion LUBA 2 AWD X / Pro (3000X / 5000X / 10000X)";
  soc = "horizon-x3";
  bspId = "LB2PX3Bsp";
  middlewareId = "LB2PX3Midware";
  internalCodes = [
    "HM441"
    "VP"
    "LB2PX3"
  ];
  productKeys = [
    "ATyVu9QkAdX"
    "a1pHsTqyoPR"
    "a1mb8v6tnAa"
  ];
  chassisMcu = "STM32H562";
  kernelVersion = "4.14.87";
  bootFormat = "android-lz4";
  rootDevice = "/dev/root";
  maxBootBytes = 16777216;
  maxSystemBytes = 268435456;
  maxBpuBytes = 104857600;
  maxAppBytes = 1610612736;
  mcuDataUart = "/dev/ttyS1";
  mcuLogUart = "/dev/ttyS2";
  mcuBaud = 1152000;
  eth0Address = "169.1.1.1/24";
  ptp4lEnabled = false;
  cameraSensors = [
    "sc132gs"
    "gc2093"
  ];
  lidarStack = [ ];
}
