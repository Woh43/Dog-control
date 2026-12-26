#!/usr/bin/env python3
"""Offline DogPad provisioning. Never listens, starts ROS or edits trust stores."""
import argparse
from datetime import datetime, timedelta, timezone
import hashlib
import ipaddress
import os
from pathlib import Path
import secrets

from phone_lan import credentials_dir, local_ip


def _credentials(address):
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

    now = datetime.now(timezone.utc)
    issuer = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, f'DogPad local CA {address}')])
    server = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, f'DogPad {address}')])
    # Never save the signing key. This CA only signs the one server below.
    signing = ec.generate_private_key(ec.SECP256R1())
    key = ec.generate_private_key(ec.SECP256R1())

    def base(subject, public_key, ca):
        return (x509.CertificateBuilder().subject_name(subject).issuer_name(issuer)
                .public_key(public_key).serial_number(x509.random_serial_number())
                .not_valid_before(now - timedelta(minutes=10))
                .not_valid_after(now + timedelta(days=365))
                .add_extension(x509.BasicConstraints(ca=ca, path_length=0 if ca else None), critical=True)
                .add_extension(x509.SubjectKeyIdentifier.from_public_key(public_key), critical=False)
                .add_extension(x509.AuthorityKeyIdentifier.from_issuer_public_key(signing.public_key()),
                               critical=False)
                .add_extension(x509.KeyUsage(digital_signature=not ca, content_commitment=False,
                               key_encipherment=False, data_encipherment=False, key_agreement=False,
                               key_cert_sign=ca, crl_sign=ca, encipher_only=False, decipher_only=False),
                               critical=True))

    ca = (base(issuer, signing.public_key(), True)
          .add_extension(x509.NameConstraints(
              permitted_subtrees=[x509.IPAddress(ipaddress.ip_network(f'{address}/32')),
                                  x509.DNSName('dogpad.invalid')], excluded_subtrees=None), critical=True)
          .sign(signing, hashes.SHA256()))
    leaf = (base(server, key.public_key(), False)
            .add_extension(x509.SubjectAlternativeName([x509.IPAddress(address)]), critical=False)
            .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
            .sign(signing, hashes.SHA256()))
    return {
        'server.crt': leaf.public_bytes(serialization.Encoding.PEM),
        'server.key': key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                        serialization.NoEncryption()),
        'dogpad-ca.cer': ca.public_bytes(serialization.Encoding.DER),
    }


def prepare(host, directory=None, *, token_only=False):
    address = local_ip(host)
    directory = Path(directory) if directory is not None else credentials_dir(address)
    directory.mkdir(exist_ok=True, mode=0o700, parents=True)
    files = {} if token_only else _credentials(address)
    files['pairing.txt'] = (secrets.token_urlsafe(18) + '\n').encode('ascii')
    for name in files:
        if os.path.lexists(directory / name):
            raise FileExistsError(f'Refusing to overwrite {directory / name}')
    for name, data in files.items():
        fd = os.open(directory / name, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
    if not token_only:
        print('Only transfer the public certificate', directory / 'dogpad-ca.cer')
        print('Check its SHA-256 fingerprint before trusting it',
              hashlib.sha256(files['dogpad-ca.cer']).hexdigest())
    print('Enter the secret from this local file on the phone', directory / 'pairing.txt')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ip', help='Stable private IPv4 address of this robot')
    parser.add_argument('--config-dir', type=Path)
    parser.add_argument('--token-only', action='store_true',
                        help='Use your own server.crt and server.key, write only pairing.txt')
    args = parser.parse_args()
    try:
        prepare(args.ip, args.config_dir, token_only=args.token_only)
    except (OSError, ValueError, ImportError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
