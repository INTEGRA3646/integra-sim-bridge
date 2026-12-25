# integra-sim-bridge

FRC 3646 Integra'nın simülatörünü gerçek WPILib robot koduna bağlayan Java kütüphanesi. Robot kodunuz bilgisayarda çalışırken motor voltajlarını simülatöre, simülatörün hesapladığı konum, hız, açı, akım ve voltajları da robot koduna taşır. Robot kodunuza eklediğiniz tek şey bir cihaz listesidir.

```
robot kodunuz  ── motor voltajı, servo darbesi ──►  simülatör
               ◄── konum, hız, açı, akım, voltaj ─
               ◄── etkinleştirme, OpMode, kontrolcü ─  (WPILib'in WebSocket eklentisiyle)
```

> **Beta.** WPILib ve Phoenix 6'nın 2027 beta sürümleriyle çalışır. Simülatör programının kendisi bu repoda değildir.

- [Gerekenler](#gerekenler)
- [Kurulum](#kurulum)
- [Çalıştırma](#çalıştırma)
- [Desteklenen cihazlar](#desteklenen-cihazlar)
- [Cihaz adları](#cihaz-adları)
- [Mesajlar ne anlatıyor?](#mesajlar-ne-anlatıyor)
- [Bağlanmıyorsa](#bağlanmıyorsa)
- [Gerçek robotta](#gerçek-robotta)
- [Simülasyonda bilinmesi gerekenler](#simülasyonda-bilinmesi-gerekenler)
- [Geliştirme](#geliştirme)

## Gerekenler

| integra-sim-bridge | Protokol | WPILib | Phoenix 6 | Java |
|---|---|---|---|---|
| 0.2.0 | 2 | 2027.1-1.0-beta | 27.0.0-beta-1 | 25 |
| 0.1.0 | 1 | 2027.1-1.0-beta | 27.0.0-beta-1 | 25 |

- Sürümler **tam olarak** bunlar olmalıdır. Simülatör başka bir WPILib, Phoenix veya protokol sürümünü reddeder.
- Phoenix 6, robotunuzda CTRE cihazı olmasa bile gereklidir; kütüphane onsuz derlenmez.
- WPILib'le gelen bir Java robot projesi yeterlidir. Ayrı bir hesap veya sunucu gerekmez.

## Kurulum

Windows'ta `./gradlew` yerine `.\gradlew` yazın.

### 1. WPILib sürümünü denetleyin

Projenizin `build.gradle` dosyasının başında şu satır olmalıdır:

```groovy
id 'org.wpilib.GradleRIO' version '2027.1-1.0-beta'
```

### 2. İki vendordep dosyasını ekleyin

Projenizin `vendordeps/` klasörüne şu iki dosyayı koyun:

- [`Phoenix6-27.0.0-beta-1.json`](example/vendordeps/Phoenix6-27.0.0-beta-1.json): zaten varsa ve sürümü aynıysa dokunmayın. "En yeni" Phoenix'i kurmayın, sürüm uymayabilir.
- [`IntegraSimBridge.json`](IntegraSimBridge.json): dosyayı elle kopyalayabilir veya proje klasöründe şunu çalıştırabilirsiniz:

  ```sh
  ./gradlew vendordep --url=https://raw.githubusercontent.com/INTEGRA3646/integra-sim-bridge/main/IntegraSimBridge.json
  ```

Kütüphaneyi Gradle bu dosyadaki adresten kendisi indirir. `build.gradle` içindeki `dependencies` bölümüne satır eklemeniz gerekmez; WPILib şablonundaki `implementation wpi.java.vendor.java()` satırı yeterlidir. `example/build.gradle` içindeki `repositories` bloğunu **kopyalamayın**, o yalnızca bu reponun kendi örneği içindir.

### 3. Simülasyon ayarını değiştirin

WPILib şablonunda `build.gradle` içinde şu iki satır bulunur:

```groovy
wpi.sim.addGui().defaultEnabled = true
wpi.sim.addDriverstation()
```

İkisini silin, yerine bunu yazın:

```groovy
wpi.sim.addWebsocketsServer().defaultEnabled = true
```

| Eklenti | Olması gereken | Neden |
|---|---|---|
| `addWebsocketsServer()` | **açık** | Simülatör sürücü istasyonunun yerine geçer ve programa buradan (port 3300) ulaşır. Kapalıysa robot etkinleşmez. |
| `addDriverstation()` | **kapalı** | Açıkken WPILib, simülatörün gönderdiği sürücü istasyonu verisini yok sayar. |
| `addGui()` | kapalı | WPILib'in kendi simülasyon penceresi de etkinleştirme ve kontrolcü verisi yazabilir. Köprüyle birlikte denenmedi. |

### 4. Cihazları tanıtın

Robot yapıcısının **sonuna** `IntegraSim.start` ekleyin. Çalışan en küçük program:

```java
package first.robot;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import io.github.integra3646.sim.IntegraSim;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.framework.TimedRobot;
import org.wpilib.hardware.bus.CANPort;

public final class Robot extends TimedRobot {
  private final TalonFX motor = new TalonFX(1, new CANBus(CANPort.CAN_S0));
  private final Gamepad gamepad = new Gamepad(0);

  public Robot() {
    IntegraSim.start(sim -> sim.talonFX("fl_drive", motor));
  }

  @Override
  public void teleopPeriodic() {
    motor.setVoltage(-6 * gamepad.getLeftY());
  }

  @Override
  public void teleopEnd() {
    motor.stopMotor();
  }
}
```

Bu program ön sol sürüş motorunu sol çubukla döndürür. `OpModeRobot` kullanan programlarda da satır aynıdır.

Bütün cihazlarla liste şöyle görünür:

```java
IntegraSim.start(sim -> sim
    .talonFX("fl_drive", driveMotor)
    .talonFX("fr_drive", rightMotor, ChassisReference.Clockwise_Positive)
    .cancoder("fl_abs", encoder)
    .pigeon2("imu", pigeon)
    .pdh("pdh", pdh)
    .talonFX("flywheel", flywheelMotor)
    .servo("flap", flapPwm)
    .servoHub("hatch", CANPort.CAN_S0, 3, 2));
```

Tam bir proje: [`example/`](example) (WPILib ve Phoenix 6 ile swerve, bir volan, bir servo, bir teleop ve 2 m giden bir otonom).

## Çalıştırma

1. Simülatörü açın.
2. Robot projesinin klasöründe `./gradlew run` yazın. WPILib 2027'de `simulateJava` yoktur, yerine `run` geçti.
3. Terminalde `connected to ...` satırını bekleyin.
4. Program OpMode kullanıyorsa simülatörün penceresinden OpMode seçin.
5. Robotu **simülatörün penceresinden** etkinleştirin. WPILib'in Driver Station'ı kullanılmaz.

- İlk iki adımın sırası önemli değildir; köprü simülatörü bekler.
- Aynı anda tek robot programı çalıştırın. Köprü, iki program açıksa simülatörün bunu fark etmesi için programa bir numara verir.
- Program terminalde `Ctrl+C` ile durur.

## Desteklenen cihazlar

| Cihaz | Satır | Koddan simülatöre | Simülatörden koda |
|---|---|---|---|
| TalonFX (Kraken X60, X44) | `talonFX(ad, motor)` | motor voltajı, fren veya boşta | rotor konumu ve hızı, besleme voltajı |
| CANcoder | `cancoder(ad, encoder)` | - | konum, hız, besleme voltajı |
| Pigeon 2 | `pigeon2(ad, gyro)` | - | üç açı, üç dönüş hızı, besleme voltajı |
| REV PDH | `pdh(ad, pdh)` | - | voltaj, 24 kanalın akımı |
| Systemcore'un PWM çıkışındaki servo | `servo(ad, pwm)` | darbe genişliği | - |
| REV Servo Hub'daki servo | `servoHub(ad, hat, canId, kanal)` | darbe genişliği | - |

Systemcore'un giriş voltajı kendiliğinden gelir, listeye yazılmaz.

Listede olmayan cihazlar (örneğin SPARK MAX, TalonFXS, CANrange, dijital ve analog girişler) desteklenmez. Kodda kalabilirler; simülatör onları görmez.

**TalonFX**

- PID, Motion Magic ve akım sınırlarını Phoenix'in kendi simülasyonu hesaplar; stator ve besleme akımını da.
- Ters takılı motor için üçüncü değer olarak `ChassisReference.Clockwise_Positive` yazın. Bu, motorun robota **nasıl takıldığını** söyler; koddaki `Inverted` ayarından ayrıdır. Ayrıntı: [birimler ve yönler](docs/PROTOCOL.md#units-and-signs).

**CANcoder**

- `MagnetOffset` ayarlıysa aynı değeri `cancoder(ad, encoder, yön, offset)` ile verin.
- CANcoder ayarını `start` satırından önce yapın.

**Pigeon 2**

- `getYaw`, `getPitch`, `getRoll` ve `getRotation2d` çalışır. `getRotation3d` çalışmaz, çünkü Phoenix bu sürümde onu benzetmiyor.

**Servo**

- `servo` satırına kodunuzun kullandığı `PWM` nesnesini verin, aynı kanal için ikinci bir nesne oluşturmayın.
- `servoHub` için önce `ServoHub` nesnesini oluşturun ve kanalda `setPowered(true)`, `setEnabled(true)` çağırın. Kanallar 0-5'tir.
- Servo Hub, REVLib 2027.0.0-beta-1 ile denendi. Bu sürümde simülasyonda `ServoHubSim` hata verir ve `ServoChannel.getPulseWidth()` yanlış değer döndürür; köprü bu yüzden ikisini de kullanmaz.

## Cihaz adları

Sürüş takımının adları sabittir ve aynen yazılmalıdır (`fl` ön sol, `fr` ön sağ, `bl` arka sol, `br` arka sağ):

| Ad | Cihaz |
|---|---|
| `fl_drive`, `fr_drive`, `bl_drive`, `br_drive` | sürüş motoru (TalonFX) |
| `fl_steer`, `fr_steer`, `bl_steer`, `br_steer` | yön motoru (TalonFX) |
| `fl_abs`, `fr_abs`, `bl_abs`, `br_abs` | modül açısı (CANcoder) |
| `imu` | Pigeon 2 |
| `pdh` | REV PDH |

- Mekanizma motorlarının ve servoların adı, simülatördeki robot dosyasında ne yazıyorsa odur. Yukarıdaki `flywheel`, `flap` ve `hatch` yalnızca örnektir.
- Eşleştirme **ada** göredir, CAN ID'sine göre değil.
- Bir ad listede bir kez geçebilir. En çok 128 cihaz tanıtılabilir.
- CAN ID'leri bütün hatlar genelinde farklı olmalıdır; Phoenix simülasyonu hatları ayırmaz.
- Listede olmayan mekanizma motoru simülatörde boşta kalır.

## Mesajlar ne anlatıyor?

Köprü terminale yazar. Her mesaj `integra-sim-bridge:` ile başlar; aynı mesaj 30 saniyede en çok bir kez yazılır.

| Mesaj | Anlamı |
|---|---|
| `waiting for the simulator on 127.0.0.1:3646` | Köprü başladı, simülatörü arıyor. Simülatör açılınca kendiliğinden bağlanır. |
| `connected to ..., 14 of 14 devices matched` | Bağlandı ve bütün cihazlar eşleşti. |
| `... "ad": the simulator has no device with this name` | Bu ad simülatörde yok. Yazımı denetleyin. Cihaz bağlanmaz, öbürleri çalışır. |
| `... "ad": the simulator has a different kind of device under this name` | Ad doğru, tür yanlış; örneğin motor adıyla CANcoder verilmiş. |
| `... "ad": in the simulator, but not in the robot code` | Simülatördeki bu cihazı listeye yazmadınız. Kullanmıyorsanız sorun değildir. |
| `the simulator refused the connection:` | Simülatör bağlantıyı kabul etmedi. Nedeni alt satırda yazar: sürüm uymuyor veya başka bir robot programı bağlı. |
| `connection lost (...), trying to reconnect` | Bağlantı koptu, neden ayraç içindedir. Köprü yeniden dener. Robotu simülatörden yeniden etkinleştirmeniz gerekir. |
| `cannot talk to the program on port 3646: ...` | Bu portta simülatör değil başka bir program var veya simülatörün sürümü farklı. |
| `device "ad" is left out: ...` | Cihaz listeye alınamadı: ad boş, iki kez kullanılmış, çok uzun ya da nesne hazır değil. |
| `no answer from ...; their neutral mode or offset may be wrong` | Phoenix bu cihaz için 3 saniyede cevap vermedi. Bağlantı yine kurulur, ama fren/boşta durumu veya offset yanlış olabilir. |
| `INTEGRA_SIM_PORT=... is not a port number, using 3646` | Ortam değişkeni yanlış yazılmış, varsayılan port kullanılıyor. |
| `start was called again, the new device list replaces the old one` | `IntegraSim.start` iki kez çağrıldı; yalnızca son liste geçerlidir. |
| `not started: ...` | Köprü başlayamadı, robot kodu onsuz devam ediyor. Nedeni satırın sonundadır. |

Bağlantı kurulduğunda yalnızca uyuşmayan veya eksik cihazlar listelenir. Satırın başında türü yazar: `talonFX`, `cancoder`, `pigeon2`, `pdh` veya `servo`.

## Bağlanmıyorsa

| Belirti | Bakılacak yer |
|---|---|
| `Could not find io.github.integra3646:integra-sim-bridge:...` | `IntegraSimBridge.json` içindeki sürüm henüz yayımlanmamış olabilir. Bu reponun `main` dalındaki dosyayı kullanın. İnternet bağlantısını da denetleyin. |
| `package io.github.integra3646.sim does not exist` | `IntegraSimBridge.json`, `vendordeps/` klasöründe değil. |
| Terminalde hiç `integra-sim-bridge:` satırı yok | `IntegraSim.start` çağrılmıyor; robot yapıcısının sonunda olmalı. |
| Yalnızca `waiting for the simulator` yazıyor | Simülatör açık mı? İki tarafta da port aynı mı? İkinci bir simülatör penceresi portu almış olabilir. |
| `the simulator refused the connection` | Alt satırı okuyun. Sürüm yazıyorsa [Gerekenler](#gerekenler) tablosuna göre düzeltin. |
| Bağlandı, ama robot etkinleşmiyor | `addWebsocketsServer()` açık, `addDriverstation()` kapalı mı? Başka bir robot programı açık kalmış mı? OpMode seçildi mi? |
| Bağlandı, etkin, ama bir motor dönmüyor | Adı `connected to` satırının altında uyuşmayan veya eksik cihaz olarak geçiyor mu? Oradaysa motor simülatöre bağlanmamıştır; eşleşen cihazlar orada yazmaz. |
| Robot ters yöne gidiyor | `Inverted` ile `ChassisReference` ayarlarını [tabloyla](docs/PROTOCOL.md#units-and-signs) karşılaştırın. |
| Swerve modülü yanlış açıda duruyor | `MagnetOffset` değerini `cancoder` satırına da yazdınız mı? |

**Port.** Köprü 3646 portunu kullanır. Değiştirmek için robot programını ve simülatörü aynı `INTEGRA_SIM_PORT` ortam değişkeniyle başlatın. Köprü yalnızca aynı bilgisayardaki simülatöre (`127.0.0.1`) bağlanır.

## Gerçek robotta

`IntegraSim.start` gerçek robotta **hiçbir şey yapmaz**: cihaz listesini istemez, iş parçacığı veya ağ bağlantısı açmaz, simülasyon sınıflarını yüklemez. Satırı robota yüklemeden önce silmeniz gerekmez.

Bu, her değişiklikte [bir testle](src/test/java/io/github/integra3646/sim/RealRobotTest.java) denetlenir. Test, Systemcore yanıtı veren veya hata fırlatan sahte bir HAL kullanır; robotun kendisinde henüz denenmedi.

## Simülasyonda bilinmesi gerekenler

- Köprü ayrı bir iş parçacığında çalışır; robot kodu onu hiç beklemez.
- Simülatör kapalıysa, donarsa veya yeniden başlarsa robot kodu çalışmaya devam eder ve köprü kendiliğinden yeniden bağlanır.
- 100 ms veri gelmezse simülatör motorları 0 V yapar, köprü de hızları ve akımları sıfırlar.
- Phoenix simülasyonu gerçek saatle çalıştığı için iki sürüş birebir aynı olmaz.
- Köprüyü kapatmak için bir şey yazmanız gerekmez. Robot programı biterken WPILib `HAL.shutdown()` çağırır, köprü o sırada kapanır; program dışarıdan durdurulursa da kapanır.

Yalnızca aynı süreçte birden çok robot kuran **testler** için:

- `start` bir `IntegraSim` döndürür; testin sonunda `close()` çağırın. Çağrılmazsa yeni robotun köprüsü eskisinin yerine geçer. Yeni köprü, eskisi tamamen durmadan bağlanmaz; `start` bunu beklemez, robot kodu devam eder.
- `HAL.shutdown()` çağrıldıktan sonra o süreçte köprü bir daha başlamaz, `HAL.initialize()` yeniden çağrılsa bile. Robotlar arasında `HAL.shutdown()` çağırmayın, `close()` yeter.

## Geliştirme

JDK 25 gerekir.

```sh
./gradlew test              # protokol, güvenlik, birim ve yön testleri
./gradlew publish           # maven/ klasörünü yeniler; kod değişince gereklidir
./gradlew checkPublished    # maven/ ile kaynak kodun aynı olduğunu denetler
cd example && ../gradlew test   # örnek robotun baştan sona testi
```

Mesaj düzeni: [`docs/PROTOCOL.md`](docs/PROTOCOL.md).

Lisans: Bu repodaki kendi kodumuz [MIT](LICENSE) lisanslıdır. Gradle sarmalayıcısı, CTRE'nin vendordep dosyası ve WPILib şablonundan gelen dosyalar kendi koşullarına tabidir: [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
