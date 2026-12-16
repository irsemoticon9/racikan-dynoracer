# Racikan Dyno Racer

Web planner untuk merakit mobil dari game DynoRacer: pilih dari 115 mobil, pasang part per slot (termasuk engine swap + katalog part mesin donornya), atur Tuning (ECU) dan Configuration (suspensi, ban, gearbox), lalu lihat hasil dyno (HP, torsi, grafik) dan rekomendasi setting untuk mode Drag 1/4 mil, Seimbang, atau Top Speed.

Build by [Irse Surya Bagaskara](https://www.threads.com/@irsemoticon_)

## Menjalankan lokal

Situs ini statis murni (tanpa build step, tanpa backend). Pilihan mobil dimuat per mobil dari `cars/<id>.json`, indeks ringannya di `data-index.js`, sprite mobil ada di `assets/cars/<id>.svg`.

```bash
python -m http.server 8766 --directory .
```

Lalu buka http://127.0.0.1:8766/

## Deploy

```bash
npx vercel deploy --prod
```

Nama folder proyek menentukan subdomain Vercel. Folder ini bernama `racikan-dynoracer`, sehingga URL production-nya https://racikan-dynoracer.vercel.app/.

## Cara hitung

Kurva torsi dan boost diinterpolasi Hermite seperti di game, lalu:

- `torque_wot(rpm, boost) = torque_curve(rpm) * (1 + boost * efisiensi_turbo)`, dibatasi limit bensin dari injector (`injector_cc * cylinders * 0.9 / 5.62` hp), fuel_limit_nm, dan power_cap bila ada.
- Part memakai efek `set`/`add`/`mul`, penggantian `turbo`/`boost_curve`, `torque_mult`, `stretch`, `boost_add`, dan pergeseran rpm boost — diterapkan dalam urutan slot yang sama seperti game (`engine.js`, port dari `CarMods.build`), dengan pengecekan `fits_engine` terhadap mesin yang sedang terpasang, penjagaan limit bensin saat ganti injector, dan penjagaan torsi clutch saat ganti gearbox build.
- ECU stage memakai logika game (`EcuStages.apply`): multiplier torsi per stage (petrol NA/boosted/diesel berbeda), tambahan boost untuk turbo pabrikan, kompensasi internals forged, dan shortfall turbo kit — turbo tanpa map/p pendukung yang cocok dibatasi boost-nya (mis. ke peak boost pabrik), spool telat 350 rpm tanpa exhaust/downpipe, efisiensi turun tanpa intercooler.
- Pemasangan part mengikuti aturan game: hanya satu part per slot, konflik `excludes`/`excludes_slots` membuang part lain, part yang tidak cocok dengan mesin/turbo/gearbox saat ini ter-prune (dan bisa kembali otomatis lewat mekanisme "shelf" saat mesin/gearbox dikembalikan), syarat `requires`/`requires_any`/`requires_groups` menjadi alasan terkunci, dan map ECU yang salah pasangan dengan turbo ditolak dengan penjelasan. Part katalog generatif game (intake/exhaust/intercooler/cam/head/throttle/header/injector/internals `tc_*`, rem, rim, BOV, gearbox swap + build + konverter, konversi drive, air suspension, twin-scroll, ECU sintetis, swap katalog + part mesin donor) sudah di-bake ke `cars/<id>.json` dengan harga dari tabel harga game.
- Estimasi 1/4 mil pada layar dyno memakai rentang referensi resmi tiap mobil, bukan simulasi drag penuh.
- Rekomendasi setting memakai aturan dari kode game: titik manis tekanan ban 0,80x, pencocokan torsi roda gear 1 dengan batas grip untuk launch, silang torsi untuk final-drive, dan plafon bensin untuk boost scale.
- Tombol **REKOMENDASI TUNING** (step Tuning) dan **REKOMENDASI CONFIGURATION** (step Configuration) di halaman racikan menghitung dari spek terbangun saat ini memakai gerbang ECU stage game (`CarTune.can_*`: launch/revs/bangs stage ≥1, boost-by-gear/rolling stage ≥2, limiter hanya dengan flash revs), rentang `tune_limits` mobil, plafon bensin, grip ban per gear, dan kurva limiter bak game (torsi dipotong di limiter lama lalu jatuh ×0,93/0,85/0,76) — lalu langsung menerapkan hasilnya ke slider dan menampilkan ringkasan alasannya. Nilai analitik itu kemudian dioptimalkan lebih lanjut memakai estimator ET sim (`RaceSim.optimize`): pencarian koordinat atas dimensi yang digerbang (boost scale, rev limiter, share boost gear 1–2, launch RPM, anti-lag line; tekanan ban, final drive, ride height, damping) yang meminimalkan ET 1/4 mil sim — nilai hanya diganti bila ET membaik >0,005 dtk, selain itu nilai analitik dipertahankan.
- Section **ECU FLASH** memodelkan `FlashCatalog` game: flash launch/revs/boost/bangs/gearbox/antilag I–III/rolling dibeli terpisah per mobil (harga game tampil untuk referensi; ECU stage membuka launch/revs/bangs di stage ≥1 dan boost di stage ≥2, gearbox software membuka flash gearbox). Flash antilag menaikkan `antilag_bar` memakai rumus game (share 0,5/0,75/1,0 dari boost limiter ×0,85). Control tuning yang gerbangnya belum terbuka otomatis disabled dan nilainya dinormalisasi seperti `CarTune.clamp_to`.
- Estimasi 1/4 mil (`sim.js`) adalah port inti `VehicleSim` game (lag spool boost, limiter, solve driveline clutch dan converter, slip ban + transfer beban, shift-point game) pada 480 Hz dengan driver drag ideal, termasuk transformasi `CarTune.geared/_bake_tuning` (faktor gear, final drive, tekanan ban, ride/damping, kurva limiter). Pada 115 mobil stock, ET sim berada dalam rentang referensi resmi untuk ±87% mobil (median error +1,9% terhadap tengah rentang) — ditampilkan sebagai estimasi di samping rentang referensi, bukan penggantinya.

## Catatan data

Situs ini adalah proyek hobi non-komersial. Data spek, nama mobil, dan sprite SVG berasal dari game DynoRacer milik pemilik haknya. Kode pada repo ini dilisensikan MIT (lihat LICENSE), sedangkan data mobil dan sprite tidak termasuk dalam lisensi tersebut. Silakan hubungi pemilik situs bila ada keberatan.
