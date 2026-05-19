from funasr import AutoModel
from funasr.utils.postprocess_utils import rich_transcription_postprocess

model_dir = "/home/wheeltec/xiaozhi-esp32-server/main/xiaozhi-server/models/SenseVoiceSmall"


model = AutoModel(
    model=model_dir,
    vad_model="fsmn-vad",
    vad_kwargs={"max_single_segment_time": 30000},
    # device="cuda:0",
    hub="hf",
    # disable_update=True,
)

# en
res = model.generate(
    # input=f"{model.model_path}/example/en.mp3",
    input=f"{model.model_path}/example/zh.mp3",
    # input="/home/wheeltec/xiaozhi-esp32-server/main/xiaozhi-server/tmp/asr_base_83fdcbaf-025e-4bcd-94eb-094071f67468_b62d7f7e-7b4e-430c-9dec-183f30dd5ee3.wav",
    cache={},
    language="auto",  # "zn", "en", "yue", "ja", "ko", "nospeech"
    use_itn=True,
    batch_size_s=60,
    merge_vad=True,  #
    merge_length_s=15,
)
text = rich_transcription_postprocess(res[0]["text"])
print("===========================\n")
print(text)

