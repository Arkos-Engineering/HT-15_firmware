import base64, pathlib
p = pathlib.Path(r'C:\Users\ben\Documents\Arkos\HT-15_firmware')
for n in ['ht15.h', 'mock_radio.c', 'main.c']:
    data = (p / n).read_bytes()
    (p / (n + '.b64')).write_text(base64.b64encode(data).decode('ascii'))
    print(n, len(data))
