export default function Home() {
  return (
    <main style={{fontFamily: 'ui-sans-serif, system-ui', padding: '40px', lineHeight: 1.6}}>
      <h1 style={{fontSize: 32, marginBottom: 8}}>ESP32-CAM: Reconnaissance de visage ? Relais (hors ligne)</h1>
      <p style={{opacity: 0.8}}>Projet minimal, fonctionnement 100% hors ligne sur le microcontr?leur.</p>

      <section style={{marginTop: 28}}>
        <h2 style={{fontSize: 22}}>Firmware</h2>
        <p>
          T?l?chargez le firmware et flashez l&apos;ESP32-CAM (AI-Thinker). Le code active un relais
          lorsque un visage autoris? est reconnu localement. Aucune connexion Internet requise.
        </p>
        <a href="/firmware/esp32cam_relay_face/esp32cam_relay_face.ino" style={{
          display: 'inline-block', marginTop: 12, padding: '10px 14px', background: '#111827', color: 'white',
          borderRadius: 8, textDecoration: 'none'
        }}>T?l?charger le firmware (.ino)</a>
      </section>

      <section style={{marginTop: 28}}>
        <h2 style={{fontSize: 22}}>C?blage (AI-Thinker)</h2>
        <ul style={{marginTop: 8}}>
          <li>Relais (module optocoupl?) IN ? GPIO 16</li>
          <li>Relais VCC ? 5V, GND ? GND</li>
          <li>Charge sur les contacts du relais selon votre besoin</li>
        </ul>
      </section>

      <section style={{marginTop: 28}}>
        <h2 style={{fontSize: 22}}>Fonctionnement</h2>
        <ol style={{marginTop: 8}}>
          <li>Au premier d?marrage, passez en mode <b>enr?lement</b> (voir firmware).</li>
          <li>Pr?sentez le visage ? ~30?50 cm, bonne luminosit?.</li>
          <li>Apr?s enr?lement, en mode surveillance, si visage reconnu ? relais activ? quelques secondes.</li>
        </ol>
      </section>

      <footer style={{marginTop: 40, fontSize: 12, opacity: 0.7}}>
        Build web d?ployable sur Vercel. Le traitement visage reste local ? l&apos;ESP32-CAM.
      </footer>
    </main>
  );
}
