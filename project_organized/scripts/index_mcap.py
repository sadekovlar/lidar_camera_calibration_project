#!/usr/bin/env python3
"""
Утилита для индексации MCAP файлов
Добавляет полный индекс к unindexed MCAP файлам для открытия в Foxglove Studio
"""

import argparse
import sys
from pathlib import Path
import time

try:
    from mcap.reader import make_reader
    from mcap.writer import Writer
    MCAP_AVAILABLE = True
except ImportError:
    MCAP_AVAILABLE = False
    print("❌ Библиотека mcap не установлена")
    print("   Установите: pip install mcap")


def index_mcap_file(input_path: Path, output_path: Path):
    """
    Индексирует MCAP файл, создавая новый файл с полным индексом
    """
    if not MCAP_AVAILABLE:
        print("❌ Библиотека mcap не доступна")
        return False
    
    print(f"📖 Чтение исходного файла: {input_path}")
    input_size = input_path.stat().st_size / (1024**3)
    print(f"   Размер: {input_size:.2f} GB")
    
    start_time = time.time()
    
    try:
        # Открываем исходный файл для чтения
        with open(input_path, 'rb') as input_file:
            reader = make_reader(input_file)
            
            # Создаем новый файл с индексом
            print(f"📝 Создание индексированного файла: {output_path}")
            with open(output_path, 'wb') as output_file:
                writer = Writer(output_file)
                writer.start(profile='ros2', library='mcap-indexer')
                
                # Словари для отслеживания уже записанных схем и каналов
                schemas_written = {}
                channels_written = {}
                
                # Копируем все сообщения и схемы
                message_count = 0
                schema_count = 0
                channel_count = 0
                
                print("   Обработка сообщений...")
                
                try:
                    for schema, channel, message in reader.iter_messages():
                        timestamp = message.log_time
                        # Записываем схему (если еще не записана)
                        if schema.id not in schemas_written:
                            schema_id = writer.register_schema(
                                name=schema.name,
                                encoding=schema.encoding,
                                data=schema.data
                            )
                            schemas_written[schema.id] = schema_id
                            schema_count += 1
                        else:
                            schema_id = schemas_written[schema.id]
                        
                        # Записываем канал (если еще не записан)
                        if channel.id not in channels_written:
                            channel_id = writer.register_channel(
                                schema_id=schema_id,
                                topic=channel.topic,
                                message_encoding=channel.message_encoding,
                                metadata=channel.metadata if hasattr(channel, 'metadata') else {}
                            )
                            channels_written[channel.id] = channel_id
                            channel_count += 1
                        else:
                            channel_id = channels_written[channel.id]
                        
                        # Записываем сообщение
                        writer.add_message(
                            channel_id=channel_id,
                            log_time=timestamp,
                            data=message.data,
                            publish_time=timestamp
                        )
                        message_count += 1
                        
                        if message_count % 50000 == 0:
                            elapsed = time.time() - start_time
                            rate = message_count / elapsed if elapsed > 0 else 0
                            print(f"   Обработано: {message_count:,} сообщений ({rate:.0f} msg/sec, {elapsed:.1f} сек)")
                except StopIteration:
                    pass
                except Exception as e:
                    print(f"   ⚠️  Ошибка при чтении сообщений: {e}")
                    import traceback
                    traceback.print_exc()
                
                # Завершаем запись (это создаст индекс)
                writer.finish()
        
        elapsed = time.time() - start_time
        output_size = output_path.stat().st_size / (1024**3)
        
        print(f"\n✅ Индексация завершена!")
        print(f"   Время: {elapsed:.1f} секунд ({elapsed/60:.1f} минут)")
        print(f"   Сообщений: {message_count:,}")
        print(f"   Схем: {schema_count}")
        print(f"   Каналов: {channel_count}")
        print(f"   Размер исходного файла: {input_size:.2f} GB")
        print(f"   Размер выходного файла: {output_size:.2f} GB")
        print(f"   Файл: {output_path}")
        
        return True
        
    except Exception as e:
        print(f"❌ Ошибка при индексации: {e}")
        import traceback
        traceback.print_exc()
        return False


def main():
    parser = argparse.ArgumentParser(
        description='Индексация MCAP файлов для Foxglove Studio',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Примеры использования:
  python3 index_mcap.py input.mcap
  python3 index_mcap.py input.mcap -o output.mcap
  python3 index_mcap.py input.mcap --output output_indexed.mcap
        """
    )
    
    parser.add_argument('input', type=str, help='Путь к исходному MCAP файлу')
    parser.add_argument('-o', '--output', type=str, default=None,
                       help='Путь к выходному файлу (по умолчанию: input_indexed.mcap)')
    
    args = parser.parse_args()
    
    input_path = Path(args.input)
    if not input_path.exists():
        print(f"❌ Файл не найден: {input_path}")
        return 1
    
    if not input_path.suffix == '.mcap':
        print(f"⚠️  Предупреждение: файл не имеет расширение .mcap")
    
    # Определяем выходной файл
    if args.output:
        output_path = Path(args.output)
    else:
        # Добавляем _indexed перед расширением
        output_path = input_path.parent / f"{input_path.stem}_indexed{input_path.suffix}"
    
    # Проверяем, что выходной файл не существует
    if output_path.exists():
        print(f"⚠️  Выходной файл уже существует: {output_path}")
        response = input("Перезаписать? (y/N): ")
        if response.lower() != 'y':
            print("Отменено")
            return 1
    
    print("═══════════════════════════════════════════════════════════════")
    print("ИНДЕКСАЦИЯ MCAP ФАЙЛА")
    print("═══════════════════════════════════════════════════════════════")
    print()
    
    success = index_mcap_file(input_path, output_path)
    
    if success:
        print()
        print("═══════════════════════════════════════════════════════════════")
        print("✅ ГОТОВО! Файл можно открыть в Foxglove Studio")
        print("═══════════════════════════════════════════════════════════════")
        return 0
    else:
        print()
        print("═══════════════════════════════════════════════════════════════")
        print("❌ ОШИБКА ПРИ ИНДЕКСАЦИИ")
        print("═══════════════════════════════════════════════════════════════")
        return 1


if __name__ == '__main__':
    sys.exit(main())
