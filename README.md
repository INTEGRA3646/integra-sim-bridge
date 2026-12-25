# integra-sim-bridge

FRC 3646 Integra'nın simülatörünü gerçek WPILib robot koduna bağlayan Java kütüphanesi. Robot kodunuz bilgisayarda çalışırken motor voltajlarını simülatöre, simülatörün hesapladığı konum, hız, açı, akım ve voltajları da robot koduna taşır.

Desteklenen cihazlar: TalonFX, CANcoder, Pigeon 2, REV PDH, PWM çıkışındaki veya REV Servo Hub'daki servo ve Systemcore giriş voltajı.

> **Beta.** WPILib ve Phoenix 6'nın 2027 beta sürümleriyle çalışır. Simülatör programının kendisi bu repoda değildir.

## Robot projesine ekleme

1. [`IntegraSimBridge.json`](IntegraSimBridge.json) dosyasını projenizin `vendordeps/` klasörüne koyun. Phoenix 6'nın vendordep dosyası da orada olmalıdır.
2. `build.gradle` içinde simülasyon ayarını şöyle yapın:

   ```groovy
   wpi.sim.addWebsocketsServer().defaultEnabled = true
   ```

   `wpi.sim.addDriverstation()` eklentisini **açmayın**: açıkken WPILib, simülatörün gönderdiği sürücü istasyonu verisini yok sayar.
3. Robot yapıcısının sonunda cihazları tanıtın:

   ```java
   IntegraSim.start(sim -> sim
       .talonFX("fl_drive", driveMotor)
       .talonFX("fr_drive", rightMotor, ChassisReference.Clockwise_Positive)
       .cancoder("fl_abs", encoder)
       .pigeon2("imu", pigeon)
       .pdh("pdh", pdh));
   ```

4. Simülatörü açın ve `./gradlew run` ile robot kodunu başlatın. Sıra önemli değildir.

- Sürüş takımının adları sabittir ve aynen yazılmalıdır (`fl` ön sol, `fr` ön sağ, `bl` arka sol, `br` arka sağ):

  | Ad | Cihaz |
  |---|---|
  | `fl_drive`, `fr_drive`, `bl_drive`, `br_drive` | sürüş motoru (TalonFX) |
  | `fl_steer`, `fr_steer`, `bl_steer`, `br_steer` | yön motoru (TalonFX) |
  | `fl_abs`, `fr_abs`, `bl_abs`, `br_abs` | modül açısı (CANcoder) |
  | `imu` | Pigeon 2 |
  | `pdh` | REV PDH |

  Eşleşmeyen cihazlar bağlanınca iki tarafta da listelenir.
- Mekanizma motorları ve servoların adı, simülatördeki robot dosyasında ne yazıyorsa odur:

  ```java
  sim.talonFX("flywheel", flywheelMotor)
     .servo("flap", new PWM(0))                       // Systemcore'un PWM çıkışı
     .servoHub("hatch", CANPort.CAN_S0, 3, 2);        // REV Servo Hub: hat, CAN ID, kanal
  ```

  Listede olmayan mekanizma motoru simülatörde boşta kalır.
- `servoHub` satırından önce `ServoHub` nesnesini oluşturun ve kanalda `setPowered(true)`, `setEnabled(true)` çağırın. REVLib 2027.0.0-beta-1 ile denendi. Bu sürümde simülasyonda `ServoHubSim` hata verir ve `ServoChannel.getPulseWidth()` yanlış değer döndürür; köprü bu yüzden ikisini de kullanmaz.
- Aynı anda tek robot programı çalıştırın. Köprü, iki program açıksa simülatörün bunu fark etmesi için programa bir numara verir.
- `ChassisReference`, motorun robota **nasıl takıldığını** söyler; koddaki `Inverted` ayarından ayrıdır. Ters takılı motor için `Clockwise_Positive` yazın. Ayrıntı: [birimler ve yönler](docs/PROTOCOL.md#units-and-signs).
- CANcoder'da `MagnetOffset` ayarlıysa aynı değeri `cancoder(ad, encoder, yön, offset)` ile verin. CANcoder ayarını `start` satırından önce yapın.
- CAN ID'leri bütün hatlar genelinde farklı olmalıdır; Phoenix simülasyonu hatları ayırmaz.
- Bağlantı noktası 3646'dır. Değiştirmek için `INTEGRA_SIM_PORT` ortam değişkenini kullanın.

Çalışan bir örnek: [`example/`](example) (WPILib ve Phoenix 6 ile swerve, bir volan, bir servo, bir teleop ve 2 m giden bir otonom).

## Gerçek robotta

`IntegraSim.start` gerçek robotta **hiçbir şey yapmaz**: cihaz listesini istemez, iş parçacığı veya ağ bağlantısı açmaz, simülasyon sınıflarını yüklemez. Bu, her değişiklikte [bir testle](src/test/java/io/github/integra3646/sim/RealRobotTest.java) denetlenir. Test, Systemcore yanıtı veren veya hata fırlatan sahte bir HAL kullanır; robotun kendisinde henüz denenmedi.

## Simülasyonda

- Köprü ayrı bir iş parçacığında çalışır; robot kodu onu hiç beklemez.
- Köprüyü kapatmak için bir şey yazmanız gerekmez. Robot programı biterken WPILib `HAL.shutdown()` çağırır, köprü o sırada kapanır; program dışarıdan durdurulursa da kapanır.
- `start` bir `IntegraSim` döndürür. `close()` yalnızca aynı süreçte birden çok robot kuran testlerde işe yarar; çağrılmazsa yeni robotun köprüsü eskisinin yerine geçer. Yeni köprü, eskisi tamamen durmadan bağlanmaz; `start` bunu beklemez, robot kodu devam eder.
- `HAL.shutdown()` çağrıldıktan sonra o süreçte köprü bir daha başlamaz, `HAL.initialize()` yeniden çağrılsa bile. Testlerinizde robotlar arasında `HAL.shutdown()` çağırmayın, `close()` yeter.
- Simülatör kapalıysa, donarsa veya yeniden başlarsa robot kodu çalışmaya devam eder ve köprü kendiliğinden yeniden bağlanır.
- 100 ms veri gelmezse simülatör motorları 0 V yapar, köprü de hızları ve akımları sıfırlar.
- Sürüm uymuyorsa bağlantı, nedeni iki tarafta da yazılarak reddedilir.
- Yalnızca bu bilgisayardaki simülatöre (`127.0.0.1`) bağlanır.
- Phoenix simülasyonu gerçek saatle çalıştığı için iki sürüş birebir aynı olmaz.
- Pigeon 2'de `getYaw`, `getPitch`, `getRoll` ve `getRotation2d` çalışır; `getRotation3d` çalışmaz, çünkü Phoenix bu sürümde onu benzetmiyor.

## Sürümler

| integra-sim-bridge | Protokol | WPILib | Phoenix 6 | Java |
|---|---|---|---|---|
| 0.2.0 | 2 | 2027.1-1.0-beta | 27.0.0-beta-1 | 25 |
| 0.1.0 | 1 | 2027.1-1.0-beta | 27.0.0-beta-1 | 25 |

## Geliştirme

JDK 25 gerekir.

```sh
./gradlew test              # protokol, güvenlik, birim ve yön testleri
./gradlew publish           # maven/ klasörünü yeniler; kod değişince gereklidir
cd example && ../gradlew test   # örnek robotun baştan sona testi
```

Mesaj düzeni: [`docs/PROTOCOL.md`](docs/PROTOCOL.md).

Lisans: Bu repodaki kendi kodumuz [MIT](LICENSE) lisanslıdır. Gradle sarmalayıcısı, CTRE'nin vendordep dosyası ve WPILib şablonundan gelen dosyalar kendi koşullarına tabidir: [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
