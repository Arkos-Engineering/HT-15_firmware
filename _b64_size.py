import pathlib
for n in ['ht15.h.b64','mock_radio.c.b64','main.c.b64']:
    p=pathlib.Path(r'C:\Users\ben\Documents\Arkos\HT-15_firmware')/n
    print(n, p.stat().st_size)
