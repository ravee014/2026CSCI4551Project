from setuptools import setup

setup(
    name='guidance',
    version='0.1.0',
    packages=['guidance'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/guidance']),
        ('share/guidance', ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'guidance = guidance.guidance_node:main',
        'audio_cue = guidance.audio_cue_node:main',
        'cue_follower = guidance.cue_follower_node:main',
    ]},
)
