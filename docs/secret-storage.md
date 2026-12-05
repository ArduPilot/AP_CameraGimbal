# Stored secrets

On the C11 and C13 the SupportProxy passphrases and the cloud-upload credentials are stored encrypted
(`enc:v1:...`) inside `camera.ini` and `rclone.conf`. The key is the 32-byte file `secret.key`, beside the file that
holds the value (mode 0600). It is made the first time a secret is saved.

## If `secret.key` is lost or replaced

The gimbal keeps working. The camera software reads each secret it cannot decrypt as empty and logs
`cannot decrypt <name>`; only the feature that needs it stops (SupportProxy is switched off, uploads cannot sign in).
The Parameters page shows "Cannot be decrypted ... enter it again" in those fields. Enter the secrets again and
they are saved under a new key.

## Resetting settings

Delete `secret.key` together with the sealed lines (or the whole `camera.ini` / `rclone.conf`). A sealed value
cannot be moved to another camera or to another setting: it opens only with its own key and name.

## The web password (`web.pass`)

The admin password is stored as a salted PBKDF2 hash (`$pbkdf2-sha256$...`), not in `secret.key`, so a lost key never
affects sign-in.

- **Missing:** the boot script creates `web.pass` holding the shipped password, `ardupilot`.
- **Damaged:** a record that cannot be read as a password or a hash would never match, locking everyone out.
  At startup the web server logs `web.pass is damaged: reset to the shipped password` and reseeds it the same way.
  Anyone who can write `web.pass` could already delete it, so this gives no new access.
- **Shipped password:** signing in with `ardupilot` only reaches the password-change page. Every other page and
  action is refused until a new password is chosen.
- **Reset by hand (SSH):** write the new password in plain text into `web.pass`. It is accepted and converted to a
  hash on the next sign-in, or delete the file and reboot to get `ardupilot` back.
